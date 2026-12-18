"""Run GPT-GEAR episodes with Claude Code as the policy instead of Codex.

GPT-GEAR's launcher (execution.launcher) starts the simulator, waits for its
session.json, then spawns `codex exec` wired to the `sim` MCP server
(protocol/mcp_server.py). This module reuses that launcher unchanged and only
swaps the agent process for `claude -p`, connected to the same MCP server with
the same tools, prompt, timeouts, logging and result validation.

Usage (with GPT-GEAR's src on PYTHONPATH and its MCP venv python):
    claude_launcher.py doctor    [gpt-gear doctor args]
    claude_launcher.py run       TASK OUTPUT [gpt-gear run args]   [claude options]
    claude_launcher.py queue     CONFIG OUTPUT [gpt-gear queue args] [claude options]
    claude_launcher.py summarize [gpt-gear summarize args]

Claude options (all optional):
    --claude-model MODEL        e.g. claude-opus-5-5 (default: your Claude Code default)
    --claude-effort LEVEL       low | medium | high | xhigh | max
    --claude-bin PATH           claude executable (default: `claude` on PATH)
    --claude-builtin-tools T    built-in Claude Code tools to allow, comma separated
                                (default: none -> only the sim MCP tools, like Codex's
                                direct_only_tool_namespaces=["mcp__sim"])
    --claude-bare               run claude with --bare (ignore your hooks, plugins,
                                CLAUDE.md, user settings); needs ANTHROPIC_API_KEY

Output files keep GPT-GEAR's names (codex_prompt.md, codex_run.json,
codex_events.jsonl, codex_stderr.log) so `summarize` and metrics keep working;
codex_events.jsonl holds Claude's stream-json events. Extra files:
claude_mcp.json, claude_system_prompt.md, claude_final.txt.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import types

try:
    from execution import launcher, batch, cli
    from execution.config import parse_args
    from protocol.feedback import DEFAULT_TOOL_OUTPUT_TOKEN_LIMIT
    from demonstrations.cache import TOOL as REFERENCE_TOOL, output_token_limit
    from demonstrations.common import reference_enabled
except ImportError as exc:  # pragma: no cover
    sys.exit(f'[Claude launcher] cannot import GPT-GEAR ({exc}); put <GPT-GEAR>/src on PYTHONPATH '
             'and run with the GPT-GEAR MCP venv python (see scripts/gptgear_claude.sh)')

THIS = Path(__file__).resolve()
EFFORTS = ('low', 'medium', 'high', 'xhigh', 'max')
CLAUDE_FLAGS = ('--claude-model', '--claude-effort', '--claude-bin', '--claude-builtin-tools')
CLAUDE_SWITCHES = ('--claude-bare',)


def split_claude_options(argv):
    """Remove --claude-* options from argv; GPT-GEAR's parsers do not know them."""
    options, rest, i = {}, [], 0
    while i < len(argv):
        arg = argv[i]
        name, eq, inline = arg.partition('=')
        if name in CLAUDE_FLAGS:
            if eq:
                value = inline
            else:
                if i + 1 >= len(argv):
                    sys.exit(f'[Claude launcher] {name} needs a value')
                value, i = argv[i + 1], i + 1
            options[name[2:].replace('-', '_')] = value
        elif arg in CLAUDE_SWITCHES:
            options[arg[2:].replace('-', '_')] = True
        else:
            rest.append(arg)
        i += 1
    effort = options.get('claude_effort')
    if effort is not None and effort not in EFFORTS:
        sys.exit(f'[Claude launcher] --claude-effort must be one of: {", ".join(EFFORTS)}')
    return options, rest


def claude_options_argv(options):
    result = []
    for key, value in options.items():
        flag = '--' + key.replace('_', '-')
        result += [flag] if value is True else [flag, value]
    return result


def claude_executable(options):
    exe = options.get('claude_bin') or shutil.which('claude')
    if not exe or not os.access(exe, os.X_OK):
        return None
    return exe


def which_shim(executable):
    """Stand-in for the launcher's `shutil` module: `which('codex')` finds claude."""
    shim = types.SimpleNamespace(**{k: getattr(shutil, k) for k in dir(shutil) if not k.startswith('__')})
    shim.which = lambda name, *a, **k: executable if name == 'codex' else shutil.which(name, *a, **k)
    return shim


# --- event-log sanitizing -------------------------------------------------------------
_original_sanitize = launcher.sanitize_event


def sanitize_event(value, secrets=()):
    """Also omit Claude's base64 image blocks ({"type":"base64","data":...})."""
    if isinstance(value, dict) and value.get('type') == 'base64' and 'data' in value:
        value = dict(value)
        data = value.pop('data')
        value['data'] = '[image body omitted]'
        value['data_omitted_chars'] = len(data) if isinstance(data, str) else None
        return value
    return _original_sanitize(value, secrets)


# --- the Claude command ----------------------------------------------------------------
def make_claude_command(options):
    def claude_command(executable, args, prompt, session):
        output = args.output
        tools = (['observe', 'act', 'status', 'finish']
                 + (['read_depth'] if getattr(args, 'measured_depth', False) else [])
                 + ([REFERENCE_TOOL] if reference_enabled(args) else []))
        mcp_config = {'mcpServers': {'sim': {
            'type': 'stdio',
            'command': str(args.codex_mcp_python),
            'args': [str(launcher.MCP_SERVER), '--session', str(output / 'session.json')],
            'env': {},
        }}}
        (output / 'claude_mcp.json').write_text(json.dumps(mcp_config, indent=2), encoding='utf-8')
        (output / 'claude_system_prompt.md').write_text(prompt, encoding='utf-8')

        # Claude Code reads MCP limits from its environment; the agent inherits os.environ.
        token_limit = DEFAULT_TOOL_OUTPUT_TOKEN_LIMIT
        if reference_enabled(args):
            token_limit = max(token_limit, output_token_limit(output))
        os.environ['MCP_TIMEOUT'] = '30000'
        os.environ['MCP_TOOL_TIMEOUT'] = str(int((session['request_timeout'] + 30) * 1000))
        os.environ['MAX_MCP_OUTPUT_TOKENS'] = str(max(token_limit, 25000))
        os.environ.setdefault('DISABLE_AUTOUPDATER', '1')

        builtin = options.get('claude_builtin_tools', '')
        command = [executable, '-p',
                   '--output-format', 'stream-json', '--verbose',
                   '--mcp-config', str(output / 'claude_mcp.json'), '--strict-mcp-config',
                   '--system-prompt-file', str(output / 'claude_system_prompt.md'),
                   '--tools', builtin,
                   '--allowedTools', ','.join(['mcp__sim__' + t for t in tools]
                                              + [t.strip() for t in builtin.split(',') if t.strip()]),
                   '--permission-mode', 'dontAsk',
                   '--no-session-persistence']
        if options.get('claude_bare'):
            command.append('--bare')
        if options.get('claude_model'):
            command += ['--model', options['claude_model']]
        if options.get('claude_effort'):
            command += ['--effort', options['claude_effort']]
        command.append(
            'Connect to the existing simulation episode; do not start simulation or another agent.\n'
            f'Session file: {json.dumps(str(output / "session.json"), ensure_ascii=False)}\n'
            'Use only the configured sim MCP tools (mcp__sim__*) for control.\n'
            + ('References ENABLED: call read_reference once after observe and before act.\n'
               if reference_enabled(args) else 'References DISABLED.\n') +
            'Begin with observe() for the initial saved record; act returns each new observation.\n'
            'observe(observation_id=N) reads history only, never captures a new frame.\n'
            'Inspect all RGB images attached to tool results directly; '
            'no separate image-opening call is needed.\n'
            'Keep going until the episode is terminal or you call finish; do not stop to ask questions.')
        return command
    return claude_command


def write_final_message(output):
    """Equivalent of codex --output-last-message: the stream-json `result` text."""
    events = Path(output) / 'codex_events.jsonl'
    if not events.is_file():
        return
    final = None
    with events.open(encoding='utf-8') as f:
        for line in f:
            try:
                event = json.loads(line)
            except ValueError:
                continue
            if event.get('type') == 'result':
                final = event
    if final is not None:
        (Path(output) / 'claude_final.txt').write_text(str(final.get('result', '')), encoding='utf-8')
        usage = {k: final.get(k) for k in ('subtype', 'is_error', 'num_turns', 'duration_ms',
                                          'total_cost_usd', 'usage', 'modelUsage') if k in final}
        (Path(output) / 'claude_usage.json').write_text(json.dumps(usage, indent=2), encoding='utf-8')


def install(options):
    exe = claude_executable(options)
    if exe is None:
        raise launcher.LaunchError('claude executable not found (install Claude Code or pass --claude-bin)', 2)
    launcher.shutil = which_shim(exe)
    launcher.codex_command = make_claude_command(options)
    launcher.sanitize_event = sanitize_event
    return exe


# --- subcommands --------------------------------------------------------------------------
def run(argv):
    options, rest = split_claude_options(argv)
    # Codex-only settings (e.g. queue's codex_model) must not leak into Claude.
    args = parse_args(rest)
    args.codex_model = None
    args.codex_reasoning_effort = None
    try:
        exe = install(options)
        print(f'[Claude launcher] using {exe}', flush=True)
        code = launcher.run(args)
    except launcher.LaunchError as exc:
        print(f'[Claude launcher] {exc}', file=sys.stderr)
        code = exc.code
    except (OSError, UnicodeError) as exc:
        print(f'[Claude launcher] preflight/artifact failure ({type(exc).__name__})', file=sys.stderr)
        code = 2
    finally:
        try:
            write_final_message(args.output)
        except OSError:
            pass
    return code


def queue(argv):
    options, rest = split_claude_options(argv)
    extra = claude_options_argv(options)
    original = batch.command

    def command(job, output, args):
        cmd = original(dict(job, **{'codex_model': None, 'codex_reasoning_effort': None}), output, args)
        # [python, -m, execution, run, ...] -> [python, this_script, run, ...]
        assert cmd[1:4] == ['-m', 'execution', 'run'], cmd[:4]
        cmd = [cmd[0], str(THIS), 'run'] + cmd[4:]
        for flag in ('--codex-model', '--codex-reasoning-effort'):
            while flag in cmd:
                i = cmd.index(flag)
                del cmd[i:i + 2]
        return cmd + extra

    batch.command = command
    if claude_executable(options) is None:
        print('[Claude launcher] warning: claude executable not found', file=sys.stderr)
    return batch.main(rest)


def doctor(argv):
    options, rest = split_claude_options(argv)
    exe = claude_executable(options)
    if exe is None:
        print('[Claude launcher] claude executable not found', file=sys.stderr)
        return 2
    cli.shutil = which_shim(exe)  # cli.doctor reports the "codex_version" of this executable
    return cli.main(['doctor', *rest])


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] in ('-h', '--help'):
        print(__doc__)
        return 0
    command, rest = argv[0], argv[1:]
    if command == 'run':
        return run(rest)
    if command == 'queue':
        return queue(rest)
    if command == 'doctor':
        return doctor(rest)
    if command == 'summarize':
        return cli.main(['summarize', *rest])
    print(f'[Claude launcher] unknown command {command}', file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
