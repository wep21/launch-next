"""Expose the native launch-next CLI without importing launch or starting a node."""

import argparse
import os

from ros2cli.command import CommandExtension


class _Forward(argparse.Action):
    """Keep leading options in their original order, including repetitions."""

    def __call__(self, parser, namespace, values, option_string=None):
        options = getattr(namespace, self.dest, None) or []
        options.append(option_string)
        if self.nargs != 0:
            options.append(values)
        setattr(namespace, self.dest, options)


class LaunchNextCommand(CommandExtension):
    """Run or inspect a launch with the Rust launch-next supervisor."""

    def add_arguments(self, parser, cli_name, *, argv=None):
        parser.allow_abbrev = False
        parser.usage = (
            "%(prog)s [run|plan|check|args] [OPTIONS] [PACKAGE] FILE [NAME:=VALUE ...]"
            "\n       %(prog)s [run|plan|check] --demo panda|nav2 [OPTIONS] [NAME:=VALUE ...]"
        )
        # argparse handles help and any flags before the first positional.
        # From there the native CLI receives the rest of argv verbatim.
        for flag, metavar, help_text in [
            ("--demo", "NAME", "Select the panda or nav2 demo"),
            ("--share", "PKG=DIR", "Set a package share directory"),
            ("--prefix", "PKG=DIR", "Set an installation prefix"),
            ("--timeout", "SECONDS", "Bound launch duration"),
            ("--grace", "SECONDS", "Wait per shutdown stage"),
        ]:
            parser.add_argument(
                flag, action=_Forward, dest="options", metavar=metavar, help=help_text
            )
        for flags, help_text in [
            (
                ("-p", "--print", "--print-description", "--dry-run"),
                "Print a resolved plan as JSON",
            ),
            (
                ("-s", "--show-args", "--show-arguments"),
                "Print launch argument declarations",
            ),
            (("-V", "--version"), "Print the native executable version"),
        ]:
            parser.add_argument(
                *flags, action=_Forward, dest="options", nargs=0, help=help_text
            )
        parser.add_argument(
            "launch_args", nargs=argparse.REMAINDER, help=argparse.SUPPRESS
        )

    def main(self, *, parser, args):
        binary = os.environ.get("LAUNCH_NEXT_BIN") or "launch-next"
        try:
            # Preserve the PID, terminal, exit code and signal handling. No shell.
            os.execvp(binary, [binary, *(args.options or []), *args.launch_args])
        except OSError as exc:
            parser.error(
                f"cannot execute {binary!r} ({exc.strerror}). "
                "Install launch-next on PATH or set LAUNCH_NEXT_BIN."
            )
