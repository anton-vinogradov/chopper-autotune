# Test Chopper Autotune in KIAUH v6

This extension lives in the Chopper repository. For a regular printer installation,
follow [Setup](../../docs/SETUP.md). The stock KIAUH menu has a separate tool
called **Klipper TMC Autotune**.

## Check the menu without a printer

From the Chopper repository root, use a Python environment with pytest and the
project dependencies. These commands create a separate KIAUH checkout at the
[version tested here](https://github.com/dw-0/kiauh/tree/8f5b21280c1e6be6963a7add63484a35c49d8d94).

```bash
work=$(mktemp -d) &&
git clone https://github.com/dw-0/kiauh.git "$work/kiauh" &&
git -C "$work/kiauh" checkout --detach 8f5b21280c1e6be6963a7add63484a35c49d8d94 &&
KIAUH_SRC_DIR="$work/kiauh" python -m pytest -q tests/test_kiauh.py
```

The test copies the extension into a temporary copy of KIAUH. It opens the real menu
loader and runs Install twice, Update and Remove against a temporary home. It checks
that the installer preserves measurements, backups, the rollback journal and
KIAUH's shell module. It simulates Git, package installation, Moonraker and
service commands. Without `KIAUH_SRC_DIR`, pytest skips the real menu test.

## Try it on a printer host

**Menu actions change the printer installation.** Use the printer account with
Git, Python 3.9 or newer and one active pair of `klipper.service` and
`moonraker.service`. KIAUH must find `~/klipper/klippy/extras`.
Both `printer.cfg` and `moonraker.conf` must be in `~/printer_data/config`.
Moonraker must answer on `127.0.0.1:7125`. For a separate Kalico tree, see
[manual setup with KLIPPY_DIR](../../docs/SETUP.md#installation-and-removal).
Chopper supports one printer per host.

Wait for the print and any measurements to finish. Keep the queue empty until
setup ends. A paused print still counts as busy. Another client can start a job
between a status check and the next action.

Use the separate checkout above. Copy the whole folder so the restart helper
can load KIAUH from that checkout. If you use another version, check that
extension number 17 is free before copying.

```bash
test -d "$work/kiauh/kiauh/extensions" &&
test ! -e "$work/kiauh/kiauh/extensions/chopper_autotune" &&
cp -R contrib/kiauh/chopper_autotune "$work/kiauh/kiauh/extensions/" &&
bash "$work/kiauh/kiauh.sh"
```

Choose **E) Extensions → 17) Chopper Autotune**. Every action downloads a
temporary copy of Chopper's `main` branch from GitHub, including removal.

- **Install** creates or refreshes `~/chopper-autotune` and the printer integration.
- **Update** needs an existing checkout. Both actions use `scripts/get.sh --no-restart`.
  An existing checkout must be clean and allow a fast-forward to `main`.
- **Remove** asks for confirmation before running `uninstall.sh` from the temporary
  copy. Older uninstallers can restart Klipper without asking. Removal keeps the checkout, shared shell module, backups and
  `~/printer_data/config/chopper-autotune/`, including `last-save.json` and all measurements.
  Removing the test copy of KIAUH leaves the printer integration in place.

When KIAUH offers to restart services, **Enter declines**. If you agree,
the extension locks the results directory again and checks the printer after
sudo authentication. It requests a restart only for the listed active services.
After installation or an update, wait ten seconds after Klipper becomes ready.
Check for [macro conflicts](../../docs/SETUP.md#macro-name-conflicts) before running
`CHOPPER_STATUS`.

## If setup stops

Read the error and the list of changed files. A failed install can leave an
updated checkout or Python environment. Keep the checkout while a config still
includes its files. Review any custom section in the named file before retrying
removal. If you see `diff -u`, compare the shell modules first. KIAUH's version
expands `$HOME` and `${HOME}` in commands and can truncate long responses.
Other macros may depend on that variable expansion.

If the printer became busy or a service failed, check the services in the
output. Follow the [recovery steps](../../docs/SETUP.md#repair-an-interrupted-setup) when idle.
