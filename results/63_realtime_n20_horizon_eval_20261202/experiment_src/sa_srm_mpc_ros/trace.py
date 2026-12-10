"""Bounded nonblocking diagnostic writer, kept out of control callbacks."""
import json
import queue
import threading


class Trace:
    def __init__(self, path):
        self.queue = queue.Queue(maxsize=10000)
        self.dropped = 0
        self.thread = None
        if path:
            self.thread = threading.Thread(target=self._run, args=(path,), daemon=True)
            self.thread.start()

    def emit(self, event, **values):
        if self.thread is None:
            return
        try:
            self.queue.put_nowait(dict(event=event, **values))
        except queue.Full:
            self.dropped += 1

    def close(self):
        if self.thread:
            try:
                self.queue.put_nowait(None)
            except queue.Full:
                return
            self.thread.join(timeout=2.)

    def _run(self, path):
        with open(path, 'w', encoding='utf8') as stream:
            while True:
                item = self.queue.get()
                if item is None:
                    stream.write(json.dumps({'event': 'trace_end', 'dropped': self.dropped}) + '\n')
                    stream.flush()
                    return
                stream.write(json.dumps(item, allow_nan=False) + '\n')
                stream.flush()
