# can0 for the XELA sensors without sudo

The XELA pads reach the PC through a VScom USB-CAN Plus adapter. `xela_server`
needs it as the SocketCAN interface `can0`, which otherwise takes two `sudo`
commands after every boot or replug.

One-time setup:

```bash
sudo ./install.sh
```

After that:

- plugging in the adapter starts `slcand` and brings `can0` up;
- unplugging it stops `slcand` and removes `can0`, so no stale process is left;
- if `slcand` exits for any other reason, the service starts it again after a second;
- running `install.sh` again is safe: it restarts the link, so restart `xela_server` after it;
- nothing here starts `xela_server` or touches the sensors.

Check: `ip -br link show can0` and `systemctl status 'xela-can@*'`.
Remove: `sudo ./install.sh --remove`.

## When the pads send nothing

Seen on 14–15 December 2026: `xela_server` reported "sensor 1 dropped: xela_server
reports no data from it", while the pads flickered blue (powered) and every cable was
seated. The VScom adapter had dropped off USB (`journalctl -k | grep "USB disconnect"`).
When `slcand` started again, it logged `ioctl TIOCSETD: Input/output error`, and the
adapter stayed stuck. `can0` was up, but no frame passed through it.

1. Check the counters: `ip -s link show can0`. RX `packets` stays at 0 while the pads
   are on. The pads send about 9 times a second per taxel even when nothing touches
   them, so a count of 0 is never "no change".
2. Restart the link: `sudo systemctl restart xela-can@ttyUSB1.service` (the instance
   name is in `systemctl status 'xela-can@*'`). Unplugging the adapter and plugging it
   into a PC port, not a hub, does the same.
3. Check the RX count again. It climbs at about 800 frames a second.
4. Start `xela_server` again with the gripper open: `xela-hardware start`
   ([hardware setup](../../docs/hardware-setup.md)).

Restarting `xela_server` or the viewer alone does not help, because the fault is below
them.

## Files

- `90-xela-vscom-can.rules`: udev rule. Matches the adapter by USB vendor
  `0403` and model `VScom_USB-CAN_Plus`, and asks systemd for the service.
- `xela-can@.service`: runs `slcand -F -o -s8 -t hw -S 3000000 /dev/<tty> can0`
  (CAN 1 Mbit/s, UART 3 Mbaud, from the XELA software manual 1.8.1), then
  `ip link set can0 up`. Bound to the device, so it ends at unplug, and
  restarted otherwise (`Restart=always`).

## Source and why it is not XELA's file as published

Adapted from XELA's own rules, <https://github.com/mcsix/can-device-rules>
(`VScom_USB-CAN_Plus/`, Apache-2.0, read 15 November 2026). Changes:

- Their rule matches USB IDs `1d6b:0002`, which is the Linux root hub, so it
  fires for every USB serial device on that hub. On this PC that includes the
  Robotiq RS-485 adapter. This rule matches the VScom adapter only.
- Their interface is `slcan<N>`; `/etc/xela/xServ.ini` here uses `can0`.
- Their rule sets the tty to mode 0777; not needed, and left out.
- `ip` replaces `ifconfig`, and the wait for the interface replaces fixed sleeps.

Limit: two VScom adapters on one PC would both ask for `can0`; the second fails.
