"""Terminal output of the tracker (follow3d_dual.py): a few lines that matter, one status line
that rewrites itself, and everything else in a console log file.

  con = Console(path)          # takes over sys.stderr: every print(file=sys.stderr) from here on goes
                               # to the file only (timestamped, the old console), not to the terminal
  con.say("calibration OK")    # file + terminal (a permanent line, with the time)
  con.status("acquire ...")    # terminal: one line, replaced by the next status() (only on a tty)
  con.notice("clamp", "...")   # say(), but at most once per `every` s per key; the repeats in between
                               # are counted and named with the next one
  con.close()                  # clears the status line, gives sys.stderr back

verbose=True: the terminal gets the file's lines too (the old console) and no status line rewriting.
"""
import datetime
import shutil
import sys
import time


def _stamp():
    return datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]


class _FileOnly:
    """Stands in for sys.stderr: whole lines, timestamped, to the console's file."""

    def __init__(self, con):
        self.con, self.buf = con, ""

    def write(self, s):
        self.buf += s
        *lines, self.buf = self.buf.split("\n")
        for line in lines:
            self.con.log(line)
        return len(s)

    def flush(self):
        pass

    def isatty(self):
        return False


class Console:
    def __init__(self, path, verbose=False, term=None, take_stderr=True, file_every_s=0.5):
        self.term = term or sys.stderr
        self.f = open(path, "a", buffering=1) if path else None
        self.path = path
        self.verbose = verbose
        self.tty = self.term.isatty() and not verbose
        self.line = ""                  # the status line on screen now ("" = none)
        self.file_every_s = file_every_s
        self.t_file = -1e9              # last status line written to the file
        self.last = {}                  # notice key -> (time of the last one shown, repeats since)
        self.saved = None
        if take_stderr:
            self.saved = sys.stderr
            sys.stderr = _FileOnly(self)

    def _file(self, msg):
        if self.f:
            t = _stamp()
            for line in str(msg).split("\n"):
                self.f.write(f"{t} {line}\n")

    def _show(self, text):
        if self.line:
            self.term.write("\r\x1b[K")
        self.term.write(text + "\n")
        if self.line:
            self.term.write(self.line)
        self.term.flush()

    def log(self, msg):
        """File only (and the terminal with verbose)."""
        self._file(msg)
        if self.verbose:
            self._show(f"{_stamp()} {msg}")

    def say(self, msg):
        """File and terminal."""
        self._file(msg)
        self._show(f"{_stamp()[:8]} {msg}")

    def notice(self, key, msg, every=2.0, now=None):
        """A guardrail acted: say it, but the same key at most once per `every` s."""
        now = time.monotonic() if now is None else now
        t, n = self.last.get(key, (-1e9, 0))
        if now - t < every:
            self.last[key] = (t, n + 1)
            self._file(f"{msg} (repeat, not shown)")
            return
        self.say(msg + (f"  [{n} more since the last notice]" if n else ""))
        self.last[key] = (now, 0)

    def status(self, msg, now=None):
        """The self-rewriting line (a tty only); into the file every file_every_s."""
        now = time.monotonic() if now is None else now
        if now - self.t_file >= self.file_every_s:
            self.t_file = now
            self.log(msg)
        if not self.tty:
            return
        width = shutil.get_terminal_size((100, 24)).columns
        self.line = msg[:max(10, width - 1)]           # a wrapped line can't be rewritten with \r
        self.term.write("\r\x1b[K" + self.line)
        self.term.flush()

    def clear_status(self):
        if self.line:
            self.term.write("\r\x1b[K")
            self.term.flush()
            self.line = ""

    def close(self):
        self.clear_status()
        if self.saved is not None:
            if isinstance(sys.stderr, _FileOnly) and sys.stderr.buf:
                self.log(sys.stderr.buf)
            sys.stderr = self.saved
            self.saved = None
        if self.f:
            self.f.close()
            self.f = None


class NullConsole:
    """For code run without a console (tests, before main() sets one up): says nothing."""
    path = None

    def say(self, msg):
        pass

    def notice(self, key, msg, every=2.0, now=None):
        pass

    def log(self, msg):
        pass

    def status(self, msg, now=None):
        pass

    def clear_status(self):
        pass

    def close(self):
        pass
