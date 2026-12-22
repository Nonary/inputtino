"""Run with python3 -m unittest discover -s tests -p test_dualsense_nodes.py -v."""

from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
FAKE_UAPI = """
#pragma once
#include <linux/types.h>
#include <sys/ioctl.h>

#define VIBESHINE_DS5_SLOTS 4
#define VIBESHINE_DS5_INPUT_SIZE 64
#define VIBESHINE_DS5_PCM_FRAME_BYTES 8
#define VIBESHINE_DS5_EVENT_OUTPUT 1
#define VIBESHINE_DS5_EVENT_PCM 2

struct vibeshine_ds5_create { __u32 slot; __u8 mac[6]; };
struct vibeshine_ds5_event { __u32 type; __u32 size; __u8 data[512]; };
#define VIBESHINE_DS5_CREATE _IOW('D', 0, struct vibeshine_ds5_create)
#define VIBESHINE_DS5_DESTROY _IO('D', 1)
"""


class DualSenseNodesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        build = Path(temp.name)
        # Compile the real backend. Redirect only its sysfs paths to the fixture
        # and provide the out-of-tree driver's interface for the linked fake.
        source = build / "inputtino/src/uhid/joypad_ps5.cpp"
        source.parent.mkdir(parents=True)
        original = ROOT / "src/uhid/joypad_ps5.cpp"
        source.write_text(original.read_text().replace('"/sys/', '"sys/'))
        uapi = build / "libvirtualgamepad/linux/vibeshine-ds5/vibeshine_ds5_uapi.h"
        uapi.parent.mkdir(parents=True)
        uapi.write_text(FAKE_UAPI)
        export_header = build / "inputtino/export_shared.h"
        export_header.write_text("#define LIBINPUTTINO_EXPORT\n")
        cls.binary = build / "dualsense_nodes"
        subprocess.run(
            [
                "c++", "-std=c++17", "-pthread",
                "-I", ROOT / "include", "-I", ROOT / "src/uhid/include",
                "-I", build, "-I", uapi.parent, source,
                ROOT / "src/c-bindings/joypad_ps5.cpp", ROOT / "tests/dualsense_nodes_fake_driver.cpp",
                "-Wl,--wrap=open,--wrap=ioctl,--wrap=poll",
                "-Wl,--wrap=_ZNSt13random_device7_M_initERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE",
                "-Wl,--wrap=_ZNSt13random_device7_M_finiEv,--wrap=_ZNSt13random_device9_M_getvalEv",
                "-o", cls.binary,
            ],
            check=True,
        )

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.hid_bus = self.root / "sys/bus/hid/devices"
        self.hid_bus.mkdir(parents=True)
        self.usb_bus = self.root / "sys/bus/usb/devices"
        self.usb_bus.mkdir(parents=True)

    def add_pad(self, number, mac, usb):
        hid_name = f"0003:054C:0CE6.{number:04X}"
        sys_devices = self.root / "sys/devices"
        if usb:
            port = f"1-{number}"
            device = sys_devices / "platform/dummy_hcd.0/usb1" / port
            interface = device / f"{port}:1.3"
            interface.mkdir(parents=True)
            (device / "idVendor").write_text("054c\n")
            (device / "idProduct").write_text("0ce6\n")
            (interface / "bInterfaceNumber").write_text("03\n")
            (self.usb_bus / port).symlink_to(device)
            (self.usb_bus / interface.name).symlink_to(interface)
            hid = interface / hid_name
        else:
            hid = sys_devices / "virtual/misc/uhid" / hid_name
        (self.hid_bus / hid_name).symlink_to(hid)
        nodes = []
        for index, names in enumerate([
            (f"event{number}", f"js{number}"),
            (f"event{number + 1}", f"js{number + 1}"),
            (f"event{number + 2}",),
        ]):
            input_dir = hid / "input" / f"input{number + index}"
            input_dir.mkdir(parents=True)
            (input_dir / "uniq").write_text(mac + "\n")
            for name in names:
                (input_dir / name).mkdir()
                nodes.append("/dev/input/" + name)
        return sorted(nodes)

    def run_backend(self, *args):
        result = subprocess.run(
            [self.binary, *args], cwd=self.root, check=True, capture_output=True, text=True
        )
        return [line.split() for line in result.stdout.splitlines()]

    def test_collision_keeps_each_pads_nodes(self):
        first = self.add_pad(10, "02:00:00:00:00:ff", usb=True)
        second = self.add_pad(20, "02:00:00:00:00:fb", usb=True)
        self.add_pad(30, "02:00:00:00:00:fc", usb=True)
        self.add_pad(40, "02:00:00:00:00:fb", usb=False)
        self.assertEqual(self.run_backend(), [["3", "3", "0"], ["0"], first, second])

    def test_enodev_preserves_uhid_lookup(self):
        self.add_pad(10, "02:00:00:00:00:ff", usb=False)
        fallback = self.add_pad(20, "02:00:00:00:00:fb", usb=False)
        self.add_pad(30, "02:00:00:00:00:fb", usb=True)
        self.assertEqual(self.run_backend("enodev"), [["3"], ["1"], fallback])

    def test_c_api_defaults_keep_each_pads_nodes(self):
        self.maxDiff = None
        first = self.add_pad(10, "", usb=True)
        second = self.add_pad(20, "", usb=True)
        (self.hid_bus / "0003:054C:0CE6.0014").rename(self.root / "second-pad")
        self.assertEqual(self.run_backend("c-api"), [[], first, second])

    def test_c_api_preserves_explicit_mac(self):
        mac = "02:00:00:00:00:fb"
        self.assertEqual(self.run_backend("c-api", mac), [[mac]])
