"""Operational writer attribution without a diagnostic journal."""

from types import SimpleNamespace
import os

from tools.diagnostics.step76.tf_authority import NativeTfStream, TfAuthority


MAP = ("map", "odom")
ODOM = ("odom", "base_link")
TF = "/tf"


def authority():
    return TfAuthority({TF: {MAP: "/slam", ODOM: "/wheel"}})


def test_same_edge_overlap_and_unrelated_publishers():
    check = authority()
    owners = {"01": "/slam", "02": "/slam", "03": "/wheel", "04": "/camera"}
    assert check.inspect(TF, MAP, "01", owners) is None
    assert check.inspect(TF, ("map", "camera"), "02", owners) is None
    assert check.inspect(TF, ODOM, "03", owners) is None
    assert check.inspect(TF, ("camera", "lens"), "04", owners) is None
    assert check.inspect(TF, MAP, "02", owners) == f"MULTIPLE_TF_AUTHORITIES:{MAP}"


def test_restart_only_conflicts_if_both_writers_send_during_overlap():
    check = authority()
    assert check.inspect(TF, MAP, "01", {"01": "/slam"}) is None
    overlap = {"01": "/slam", "02": "/slam"}
    assert check.inspect(TF, MAP, "02", overlap) is None
    assert check.inspect(TF, MAP, "02", {"02": "/slam"}) is None
    assert check.inspect(TF, MAP, "01", {"02": "/slam"}) is None
    assert check.inspect(TF, MAP, "02", overlap) is None
    assert check.inspect(TF, MAP, "01", overlap) == f"MULTIPLE_TF_AUTHORITIES:{MAP}"


def test_discovery_transition_only_refuses_resolved_foreign_edge():
    check = authority()
    assert check.inspect(TF, MAP, "", {}) is None
    assert check.inspect(TF, MAP, "01", {}) is None
    assert check.inspect(TF, MAP, "01", {"01": None}) is None
    assert check.refresh(TF, {"01": "/slam"}) is None
    assert check.inspect(TF, MAP, "02", {"02": None}) is None
    assert check.refresh(TF, {"02": "/other"}) == f"UNEXPECTED_TF_AUTHORITY:{MAP}:/other"
    assert check.inspect(TF, ODOM, "03", {"03": None}) is None
    assert check.refresh(TF, {}) is None
    assert not check.pending


def test_private_pipe_reassembles_records_and_handles_exit():
    fd, writer = os.pipe()
    try:
        os.set_blocking(fd, False)
        stream = SimpleNamespace(fd=fd, ended=False, pending=b"", received=0, invalid=0)
        assert list(NativeTfStream.poll(stream)) == []
        os.write(writer, b'TF_RECEIPT /tf 01 42 "map"')
        assert list(NativeTfStream.poll(stream)) == []
        os.write(writer, b' "odom"\nmalformed\nTF_RECEIPT /tf 02 43 "odom" "base_link"\n')
        assert list(NativeTfStream.poll(stream)) == [(TF, MAP, "01"), (TF, ODOM, "02")]
        assert (stream.received, stream.invalid) == (2, 1)
    finally:
        os.close(writer)
        try:
            assert list(NativeTfStream.poll(stream)) == []
            assert stream.ended
        finally:
            os.close(fd)


def test_one_shot_before_discovery_can_reveal_foreign_writer():
    check = authority()
    assert check.inspect(TF, MAP, "01", {}) is None
    assert check.pending_topics() == {TF}
    assert check.refresh(TF, {}) is None
    assert check.refresh(TF, {"01": None}) is None
    assert check.refresh(TF, {"01": "/foreign"}) == f"UNEXPECTED_TF_AUTHORITY:{MAP}:/foreign"
    assert check.delayed_attributions == 1
    assert not check.pending_topics()


def test_pending_one_shot_is_bounded_and_does_not_prove_restart_overlap():
    check = authority()
    for gid in range(1, 200):
        assert check.inspect(TF, MAP, f"{gid:02x}", {}) is None
    assert check.undiscovered == {(TF, MAP): "c7"}
    assert check.superseded_undiscovered == 198
    assert check.refresh(TF, {"c7": "/slam", "01": "/slam"}) is None
    assert check.inspect(TF, MAP, "01", {"c7": "/slam", "01": "/slam"}) is None
    assert check.delayed_attributions == 1
