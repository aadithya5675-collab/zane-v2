from zane_dashboard import server


def test_modes():
    assert 'motors:=false' in server.MODES['scan'] and 'nav:=false' in server.MODES['scan']
    assert 'motors:=true' in server.MODES['run']


def test_leftover_pids_never_includes_self():
    import os
    assert os.getpid() not in server.leftover_pids()
