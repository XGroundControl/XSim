"""Readiness of a private roscore. No product process or clock is timed here."""
import http.client
import os
import time
import xmlrpc.client
from pathlib import Path


class _LocalTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = .5
        return connection


def wait_for_master(process, seconds=30):
    """Require a child of the test's roscore and an initialized run ID."""
    uri = os.environ['ROS_MASTER_URI']
    if not uri.startswith('http://127.0.0.1:'):
        raise ValueError('expected a private loopback ROS master')
    started = time.monotonic()
    while time.monotonic() - started < seconds:
        code = process.poll()
        if code is not None:
            raise AssertionError('private roscore exited before startup, status %d' % code)
        try:
            with xmlrpc.client.ServerProxy(uri, transport=_LocalTransport()) as rpc:
                status, _, pid = rpc.getPid('/xsim_test')
                if status == 1 and type(pid) is int and pid > 0:
                    # roslaunch uses setsid for the master. Check PPid, not PGID.
                    stat = Path('/proc/%d/stat' % pid).read_text()
                    parent = int(stat.rsplit(')', 1)[1].split()[1])
                    if parent != process.pid:
                        raise AssertionError('ROS master belongs to another launcher')
                    status, _, run_id = rpc.getParam('/xsim_test', '/run_id')
                    if status == 1 and isinstance(run_id, str) and run_id:
                        print('private ROS master fixture ready in %.3fs' %
                              (time.monotonic() - started), flush=True)
                        return pid, run_id
        except (OSError, http.client.HTTPException, xmlrpc.client.Error):
            pass
        time.sleep(.05)
    raise AssertionError('private roscore did not initialize its PID and /run_id')
