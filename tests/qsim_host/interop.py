# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Three real processes, local TCP only; this is not a physics/board test."""
import pathlib
import subprocess
import sys
import time

peer_path, sample_path, root = sys.argv[1:]
root = pathlib.Path(root)
processes = []
try:
    peer = subprocess.Popen([peer_path], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    processes.append(peer)
    # Bounded discovery startup; peer errors are also checked below.
    time.sleep(1)
    rx = subprocess.Popen([sample_path, str(root / 'tests/sample/qsim/rx.json'), '5'],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    processes.append(rx)
    tx = subprocess.run([sample_path, str(root / 'tests/sample/qsim/tx.json'), '1', '1.0', '0.0'],
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=12)
    rx_log = rx.communicate(timeout=12)[0]
    peer_log = peer.communicate(timeout=12)[0]
    print(tx.stdout, rx_log, peer_log, sep='\n')
    assert tx.returncode == rx.returncode == peer.returncode == 0
    assert 'a=1 b=2' in rx_log, 'RX failed to decode/reorder the embedded-NUL state payload'
    assert 'COMMAND_BYTES_OK' in peer_log, 'TX protobuf byte integrity was not confirmed'
    print('Real Zenoh TX/RX across three processes: PASS')
finally:
    for process in processes:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
