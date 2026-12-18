# Time sync harness

Feeds synthetic Mid-360 packets in real time into `src/comm/pub_handler.cpp`
and `src/comm/time_sync_monitor.cpp` and checks the frames, IMU samples, log
lines and `/diagnostics` status that come out. No ROS install and no lidar are
needed.

```bash
test/time_sync_harness/run.sh ../Livox-SDK2/include        # all scenarios: -O2, -O3 + UBSan/ASan, TSan
test/time_sync_harness/run.sh ../Livox-SDK2/include T2 T3  # selected scenarios
```

| # | Scenario | Pass condition |
|---|---|---|
| T1 | PTP synced all the time | IMU and point times equal the device time; frames cut on device-time 100 ms boundaries |
| T2 | no sync -> PTP in the middle of a frame | no frame mixes the two time bases; exactly one partial frame dropped; IMU keeps flowing |
| T3 | PTP -> no sync in the middle of a frame | same as T2 |
| T4 | `time_sync_policy=require` while not synced | no IMU and no points until sync, then both flow |
| T5 | device clock 37 s ahead (PTP master distributing TAI) | WARN with the TAI hint (once per 5 s); timestamps unchanged |
| T6 | no sync, PC clock stepped -1 s and +1 s | frames keep coming at 10 Hz (gap <= 150 ms) |
| T7 | device clock going back by 5 ms | WARN "went back" |
| T8 | two lidars, one synced and one not | each framed on its own clock at 10 Hz |

Every scenario also checks that `/diagnostics` turns ERROR after 1 s without packets.
