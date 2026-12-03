"""Operational TF writer identity, independent of evidence files."""

from dataclasses import dataclass, field
import os
import shlex
import subprocess


@dataclass
class EdgeWitnesses:
    writers: frozenset = frozenset()
    seen: set = field(default_factory=set)


class TfAuthority:
    def __init__(self, expected):
        self.expected = expected
        self.edges = {}
        self.pending = set()
        # Discovery can lag a receipt. Keep the latest undiscovered GID
        # per protected edge, independent of how many endpoints appear.
        self.undiscovered = {}
        self.superseded_undiscovered = 0
        self.delayed_attributions = 0

    def pending_topics(self):
        return {key[0] for key in self.pending} | {key[0] for key in self.undiscovered}

    def refresh(self, topic, owners):
        """Resolve retained receipt identity, never historical concurrency."""
        for key, gid in tuple(self.undiscovered.items()):
            receipt_topic, pair = key
            if receipt_topic == topic and gid in owners:
                del self.undiscovered[key]
                self.pending.add((topic, pair, gid))
        conflict = None
        for key in tuple(self.pending):
            receipt_topic, pair, gid = key
            if receipt_topic != topic:
                continue
            if gid in owners and owners[gid] is None:
                continue
            self.pending.remove(key)
            if gid not in owners:
                continue
            self.delayed_attributions += 1
            if owners[gid] != self.expected[topic][pair] and conflict is None:
                conflict = f"UNEXPECTED_TF_AUTHORITY:{pair}:{owners[gid]}"
            # A delayed expected-owner receipt predates the resolved
            # discovery state and cannot prove concurrent publication.
        return conflict

    def inspect(self, topic, pair, gid, owners):
        """Use a current discovery snapshot, never a lifetime set of GIDs."""
        expected_owner = self.expected.get(topic, {}).get(pair)
        if expected_owner is None or not gid:
            return None
        if gid not in owners:
            key = topic, pair
            previous = self.undiscovered.get(key)
            if previous is not None and previous != gid:
                self.superseded_undiscovered += 1
            self.undiscovered[key] = gid
            return None
        owner = owners[gid]
        if owner is None:
            # Keep one witness per currently discovered unresolved writer
            # and protected edge; refresh prunes departed writers.
            self.pending.add((topic, pair, gid))
            return None
        if owner != expected_owner:
            return f"UNEXPECTED_TF_AUTHORITY:{pair}:{owner}"

        witnesses = self.edges.setdefault((topic, pair), EdgeWitnesses())
        writers = frozenset(key for key, name in owners.items() if name == expected_owner)
        if writers != witnesses.writers:
            # A newly visible endpoint can be a restart. Establish overlap
            # from edge-specific samples received in this discovery state.
            witnesses.writers = writers
            witnesses.seen.clear()
        witnesses.seen.add(gid)
        if len(witnesses.seen) > 1:
            return f"MULTIPLE_TF_AUTHORITIES:{pair}"
        return None


class NativeTfStream:
    """Receive rclcpp MessageInfo over a private pipe, never a journal."""

    def __init__(self, executable):
        self.child = subprocess.Popen(
            [str(executable), "--live"], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        )
        self.fd = self.child.stdout.fileno()
        os.set_blocking(self.fd, False)
        self.pending = b""
        self.received = 0
        self.invalid = 0
        self.ended = False

    def poll(self):
        if self.ended:
            return
        try:
            chunk = os.read(self.fd, 65536)
        except BlockingIOError:
            return
        if not chunk:
            self.ended = True
            return
        *lines, self.pending = (self.pending + chunk).split(b"\n")
        for line in lines:
            try:
                tag, topic, gid, stamp, parent, child = shlex.split(line.decode())
                if (tag != "TF_RECEIPT" or topic != "/tf" or not any(bytes.fromhex(gid))
                        or int(stamp) < 0):
                    raise ValueError
            except (UnicodeError, ValueError):
                self.invalid += 1
                continue
            self.received += 1
            yield topic, (parent, child), gid

    def close(self):
        if self.child.poll() is None:
            self.child.terminate()
            try:
                self.child.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
        self.child.stdout.close()
