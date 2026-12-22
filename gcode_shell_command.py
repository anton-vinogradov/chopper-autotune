# Run a shell command via gcode
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import codecs
import os
import shlex
import subprocess
import logging


class ShellCommand:
    def __init__(self, config):
        self.name = config.get_name().split()[-1]
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        cmd = config.get('command')
        cmd = os.path.expanduser(cmd)
        self.command = shlex.split(cmd)
        self.timeout = config.getfloat('timeout', 2., above=0.)
        self.verbose = config.getboolean('verbose', True)
        self.proc_fd = None
        self.handler = None
        self.partial_output = ""
        self.gcode.register_mux_command(
            "RUN_SHELL_COMMAND", "CMD", self.name,
            self.cmd_RUN_SHELL_COMMAND,
            desc=self.cmd_RUN_SHELL_COMMAND_help)

    def _stop_output(self):
        if self.handler is not None:
            self.printer.get_reactor().unregister_fd(self.handler)
            self.handler = None
        self.proc_fd = None

    def _process_output(self, eventtime):
        if self.proc_fd is None:
            return False
        try:
            data = os.read(self.proc_fd, 4096)
        except BlockingIOError:
            return False
        except OSError:
            logging.exception("shell_command: reading %s failed", self.name)
            self.gcode.respond_info("Command {%s} output incomplete" % self.name)
            self._stop_output()
            return False
        if not data:
            # A closed pipe stays readable even if the child is still running.
            self._stop_output()
            return False
        lines, newline, self.partial_output = (
            self.partial_output + self.decoder.decode(data)).rpartition('\n')
        if newline:
            self.gcode.respond_info(lines + newline)
        return True

    def _finish_output(self):
        # A child can exit before the reactor handles the last reads. A grandchild
        # can also keep writing. Limit the final drain to 1 MiB.
        for _ in range(256):
            if not self._process_output(None):
                break
        else:
            self.gcode.respond_info("Command {%s} output may be incomplete" % self.name)
        tail = self.partial_output + self.decoder.decode(b'', final=True)
        if tail:
            self.gcode.respond_info(tail)

    def _wait(self, proc, reactor, timeout):
        eventtime = reactor.monotonic()
        endtime = eventtime + timeout
        while eventtime < endtime and proc.poll() is None:
            eventtime = reactor.pause(min(eventtime + .05, endtime))
        return proc.poll()

    cmd_RUN_SHELL_COMMAND_help = "Run a linux shell command"

    def cmd_RUN_SHELL_COMMAND(self, params):
        gcode_params = params.get('PARAMS', '')
        try:
            gcode_params = shlex.split(gcode_params)
        except ValueError as e:
            raise self.gcode.error(
                "Error parsing parameters for {%s}: %s" % (self.name, e))
        reactor = self.printer.get_reactor()
        try:
            proc = subprocess.Popen(
                self.command + gcode_params, stderr=subprocess.STDOUT,
                stdout=subprocess.PIPE if self.verbose else subprocess.DEVNULL)
        except Exception:
            logging.exception(
                "shell_command: Command {%s} failed" % (self.name))
            raise self.gcode.error("Error running command {%s}" % (self.name))
        try:
            if self.verbose:
                self.proc_fd = proc.stdout.fileno()
                os.set_blocking(self.proc_fd, False)
                self.decoder = codecs.getincrementaldecoder('utf-8')(errors='replace')
                self.partial_output = ""
                self.gcode.respond_info("Running Command {%s}...:" % self.name)
                self.handler = reactor.register_fd(self.proc_fd, self._process_output)
            status = self._wait(proc, reactor, self.timeout)
            if status is None:
                proc.terminate()
                # Give the child a chance to clean up. Never block Klipper on wait().
                if self._wait(proc, reactor, 1.) is None:
                    proc.kill()
                    if self._wait(proc, reactor, 1.) is None:
                        logging.error("shell_command: Command {%s} pid %d still running after kill",
                                      self.name, proc.pid)
            if self.verbose:
                self._finish_output()
                if status is None:
                    msg = "timed out"
                elif status:
                    msg = "exited with status %d" % status
                else:
                    msg = "finished"
                self.gcode.respond_info("Command {%s} %s" % (self.name, msg))
        finally:
            self._stop_output()
            if proc.stdout is not None:
                proc.stdout.close()


def load_config_prefix(config):
    return ShellCommand(config)
