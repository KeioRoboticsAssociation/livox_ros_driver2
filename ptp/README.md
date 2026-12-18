# Mid-360 の PTP 時刻同期（PC 側の設定）

ロボット PC を PTP の親（グランドマスター）にして、PC の時計（UTC）を Mid-360 に配る。
Mid-360 が同期すると、点群と IMU のパケットに Mid-360 が測った瞬間の時刻が、ROS と同じ基準で付く。
ドライバは同期中のパケット（time_type 1 または 2）の時刻をそのまま使う。

## 入っているもの

| ファイル | 入れる場所 | 中身 |
|---|---|---|
| `ptp4l_mid360.conf` | `/etc/linuxptp/` | ptp4l の設定。親専用（serverOnly）、UDPv4、E2E、domain 0 |
| `livox-ptp` | `/etc/default/` | つなぐ NIC（`LIVOX_PTP_IFACE`）と方式（`LIVOX_PTP_MODE` = hardware / software） |
| `livox-ptp4l.service` | `/etc/systemd/system/` | ptp4l を起動。落ちたら再起動 |
| `livox-phc2sys.service` | `/etc/systemd/system/` | ハードウェア方式のときだけ。NIC の時計を PC の時計にそろえ続ける |
| `install.sh` | | 上のファイルを置いて systemd で有効にする |

Ubuntu の linuxptp に入っている `ptp4l@.service` / `phc2sys@.service` は使わない。
`phc2sys@.service` は NIC の時計から PC の時計を合わせる、逆向きの設定になっている。

## 1. NIC を確かめる

```bash
sudo apt install linuxptp ethtool
ethtool -T <NIC>     # 例: ethtool -T enp3s0
```

`hardware-transmit`、`hardware-receive`、`hardware-raw-clock` があり、`PTP Hardware Clock:` に番号が出ればハードウェア方式、なければソフトウェア方式になる。
Intel のオンボード NIC はたいていハードウェア、USB の LAN アダプタはたいていソフトウェア。

| 方式 | 動くもの | 精度の目安 |
|---|---|---|
| hardware | `ptp4l` が NIC の時計を配り、`phc2sys -s CLOCK_REALTIME -c <NIC> -O 0` が NIC の時計を PC の時計にそろえる | 1 µs 前後 |
| software | `ptp4l` が PC の時計をそのまま配る | 数十 µs 前後 |

点の間隔が 5 µs、LIO が気にするのが 1 ms 単位なので、ソフトウェア方式でも十分。

## 2. 入れる

```bash
cd livox_ros_driver2/ptp
sudo ./install.sh <NIC>              # 方式は ethtool -T で自動で選ぶ
sudo ./install.sh <NIC> software     # 方式を指定する場合
```

次の起動からは、PC の起動時に livox-ptp4l（と livox-phc2sys）が自動で動く。
NIC や方式を変えるときは `install.sh` をもう一度実行する。外すときは `sudo ./install.sh --uninstall`。

## 3. 確かめる

```bash
systemctl status livox-ptp4l
journalctl -u livox-ptp4l -b | grep 'grand master'   # "assuming the grand master role" が出る
journalctl -u livox-phc2sys -f                         # ハードウェア方式のみ。rms / max が数千 ns 以下
```

ドライバを起動すると、数秒から 30 秒ほどで次のログが出る。

```
[livox_lidar_publisher]: Lidar 192.168.1.151: time sync detected (time_type 1, PTP/gPTP). Publishing device timestamps.
```

状態は `/diagnostics` に 1 秒ごとに出る。

```bash
ros2 topic echo /diagnostics                # message と values を見る
ros2 run rqt_robot_monitor rqt_robot_monitor
```

`time-synced (PTP/gPTP), offset median -0.6 ms` のように OK になっていればよい。
offset は「Mid-360 の時刻 − 受信したときの PC の時刻」で、通信の遅れの分だけ少し負になる。
最後に `livox_time_check.py` で IMU と点群の時刻を確かめる。

## 運用の決まり

1. Mid-360 は NIC に直結する。スイッチを挟むなら PTP のマルチキャスト（224.0.1.129、UDP 319 / 320）を通すこと。
2. ufw を使うなら PTP のポートを開ける: `sudo ufw allow in on <NIC> proto udp to any port 319:320`
3. 同じネットワークに別の PTP の親を置かない。
4. 走行中に PC の時計を大きく合わせ直さない。ロボット PC では自動の時刻同期を止め（`sudo timedatectl set-ntp false`）、
   時計は研究室で合わせる（`sudo timedatectl set-ntp true` で合わせてから `false` に戻す）。
   ハードウェア方式では、PC の時計が 0.1 秒以上飛ぶと phc2sys が NIC の時計も飛ばす。そのとき Mid-360 がどう追従するかは確かめていない。

## ドライバのパラメータ

launch ファイル（`launch_ROS2/*.py`）で設定する。

| 名前 | 既定値 | 意味 |
|---|---|---|
| `time_sync_policy` | `fallback` | 同期していないパケット（time_type 0）の扱い。`fallback` は PC の受信時刻を付けて出す。`require` は IMU も点群も捨てる |
| `max_time_offset_ms` | `50.0` | 同期中、Mid-360 の時刻と PC の時刻の差がこれを超えたら警告する（5 秒に 1 回） |
| `publish_time_sync_diagnostics` | `true` | `/diagnostics` に LiDAR ごとの同期の状態を 1 Hz で出す |

同期がつながった・外れた瞬間は、組み立て中のフレーム（前の基準の点）を捨てて、新しいフレームを始める。
1 つのフレームに PC の時刻と Mid-360 の時刻が混ざることはない。失うのは切り替わりごとに最大 1 フレーム。

`/diagnostics` のレベル:

| レベル | 条件 |
|---|---|
| OK | PTP / GPS で同期中で、差がしきい値以内 |
| WARN | 同期なしで PC の時刻を付けて出している（fallback）、または差がしきい値を超えた |
| ERROR | 同期なしで何も出していない（require）、または 1 秒以上パケットが来ていない |

## よくある失敗

| 症状 | 原因と対処 |
|---|---|
| `not time-synced` が出続け、time_type が 0 のまま | `systemctl status livox-ptp4l` で動いているか。`/etc/default/livox-ptp` の NIC が Mid-360 をつないだものか。ufw やスイッチが PTP を止めていないか |
| 差が約 37 秒（`TAI` の警告） | 親が TAI で配っている。`phc2sys -O 0` になっていない、または Ubuntu の `phc2sys@.service` などが別に動いている |
| ハードウェア方式で、差が数秒〜数十年 | livox-phc2sys が動いていない（NIC の時計が PC の時計にそろっていない）。`systemctl status livox-phc2sys` |
| `device time ... went back` の警告 | 親の時計が戻った（PC の時計を合わせ直した）。走行中は時計を合わせない |
| `port 1 ... FAULTY` が journal に出る | ケーブルが抜けている、または NIC がリンクしていない |
