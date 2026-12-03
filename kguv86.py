# Copyright 2011 Dan Smith <dsmith@danplanet.com>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

"""Wouxun KG-UV86 radio management module

Memory layout (16 KiB EEPROM, addresses wrap every 0x4000 bytes).
Taken from the factory CPS (UV86 V2.7, WriFreq.cs) and from the
calibration bookmarks made with ImHex:

  0x0000  400 channels x 16 bytes
  0x1B00  15 DTMF encoder groups x 16 bytes
  0x1CA0  ANI code (bytes 10..15)
  0x1CB0  ANI send flags / DTMF speed
  0x1E20  Function settings (3 rows of 16 bytes)
  0x1F00  2 VFO records (2 rows of 16 bytes each); the UV86 uses the
          second one only, the first is a template leftover
  0x2000  400 channel names x 16 bytes (6 chars used)
  0x3C00  Power-on message (2 x 7 chars)
  0x3C40+ Calibration. The factory CPS never reads or writes this area:
    0x3E80  UHF high power table
    0x3EA0  UHF low power table
    0x3F00  VHF high power table
    0x3F40  VHF low power table
    0x3FAA  Battery thresholds (0x3FAE = top icon segment)
    0x3FC0  Band limits
    Other tables (0x3EB0, 0x3F60-0x3FA9, 0x3FCA, 0x3FE0) are exposed raw
    and are not identified.

Bench results (wattmeter, tinySA, second radio):
  - TX modulation/deviation is not in the EEPROM. None of the per-slice
    tables (0x3EB0, 0x3F90, 0x3FE0), the loose bytes 0x3FA0-0x3FA8 and
    0x3FCA-0x3FCF, or the all-zero tables (0x3E90, 0x3F10, 0x3F20,
    0x3F30, 0x3F50) changed TX audio or power.
  - 0x3F80 changed neither squelch (wide/narrow) nor the RSSI meter.

The factory CPS "Engineer Mode" menu is a stub: it only toggles a check
mark and "Load Debug Data" has no code behind it.
"""

import logging
import struct

from chirp import util, chirp_common, bitwise, memmap, errors, directory
from chirp.settings import RadioSetting, RadioSettingGroup, \
    RadioSettingValueBoolean, RadioSettingValueList, \
    RadioSettingValueInteger, RadioSettingValueString, \
    RadioSettingValueFloat, RadioSettings

LOG = logging.getLogger(__name__)

MEM_SIZE = 0x4000
BLOCK_SIZE = 0x40
NUM_CHANNELS = 400

_MEM_FORMAT = """
#seekto 0x0000;
struct {
  lbcd rxfreq[4];
  lbcd txfreq[4];
  ul16 rxtone;
  ul16 txtone;
  u8 scode;
  u8 unknown1;
  u8 unknown2:7,
     lowpower:1;
  u8 unknown3:1,
     wide:1,
     unknown4:2,
     bcl:1,
     scan:1,
     pttid:2;
} memory[400];

#seekto 0x1B00;
struct {
  u8 code[6];
  u8 unused[10];
} dtmf_groups[15];

#seekto 0x1CA0;
struct {
  u8 unknown1[10];
  u8 ani_code[6];
  u8 unknown2:6,
     ani_on_release:1,
     ani_on_press:1;
  u8 unknown3;
  u8 dtmf_on_time;
  u8 dtmf_off_time;
  u8 unknown4[12];
} ani;

#seekto 0x1E20;
struct {
  u8 squelch;
  u8 unknown01[2];
  u8 save_mode;
  u8 vox;
  u8 unknown05;
  u8 auto_backlight;
  u8 tdr;
  u8 beep;
  u8 tot;
  u8 unknown0a[4];
  u8 voice;
  u8 unknown0f;

  u8 dtmf_sidetone;
  u8 unknown11;
  u8 scan_mode;
  u8 pttid;
  u8 ptt_delay;
  u8 ch_a_display;
  u8 ch_b_display;
  u8 bcl;
  u8 auto_lock;
  u8 unknown19;
  u8 ptt_mode;
  u8 unknown1b[2];
  u8 backlight_wait;
  u8 backlight_rx;
  u8 backlight_tx;

  u8 alarm_mode;
  u8 unknown21;
  u8 tx_under_tdr;
  u8 tail_noise_clear;
  u8 rpt_noise_clear;
  u8 rpt_noise_detect;
  u8 poweron_display;
  u8 roger;
  u8 work_mode_mirror;
  u8 unknown29;
  u8 unknown2a:3,
     fm_radio:1,
     alarm_sound:1,
     unknown2a_2:1,
     reset_enable:1,
     menu_enable:1;
  u8 switch_mode_enable;
  u8 work_mode;
  u8 keypad_lock;
  u8 unknown2e[2];
} settings;

#seekto 0x1F00;
struct {
  u8 unknown1[8];
  u8 freq[8];
  lbcd offset[4];
  u8 unknown2[2];
  ul16 rxtone;
  ul16 txtone;
  u8 band;
  u8 unknown3;
  u8 sftd:4,
     scode:4;
  u8 unknown4;
  u8 step:4,
     unknown5:4;
  u8 lowpower:1,
     narrow:1,
     unknown6:6;
} vfo[2];

#seekto 0x2000;
struct {
  u8 name[6];
  u8 unused[10];
} names[400];

#seekto 0x3C00;
struct {
  char line1[7];
  char line2[7];
} poweron_msg;

#seekto 0x3E80;
u8 cal_lo[320];

struct {
  u8 unknown0;
  bbcd vhf_start[2];
  bbcd vhf_stop[2];
  u8 unknown5;
  bbcd uhf_start[2];
  bbcd uhf_stop[2];
  u8 unknown10[6];
} limits;

u8 cal_hi[48];
"""

# The radio's own DCS table (from the factory CPS). Note it includes 645,
# which is not in CHIRP's standard list. Index 1..105 = normal polarity,
# 106..210 = inverted.
DTCS_CODES = (
    23, 25, 26, 31, 32, 36, 43, 47, 51, 53, 54, 65, 71, 72, 73, 74,
    114, 115, 116, 122, 125, 131, 132, 134, 143, 145, 152, 155, 156, 162,
    165, 172, 174, 205, 212, 223, 225, 226, 243, 244, 245, 246, 251, 252,
    255, 261, 263, 265, 266, 271, 274, 306, 311, 315, 325, 331, 332, 343,
    346, 351, 356, 364, 365, 371, 411, 412, 413, 423, 431, 432, 445, 446,
    452, 454, 455, 462, 464, 465, 466, 503, 506, 516, 523, 526, 532, 546,
    565, 606, 612, 624, 627, 631, 632, 645, 654, 662, 664, 703, 712, 723,
    731, 732, 734, 743, 754)

DTMF_CHARS = "0123456789ABCD*#"

POWER_LEVELS = [chirp_common.PowerLevel("High", watts=5.00),
                chirp_common.PowerLevel("Low", watts=1.00)]
PTTID_LIST = ["OFF", "BOT", "EOT", "BOTH"]
SCODE_LIST = ["ID+%d" % x for x in range(1, 16)]
STEPS = [2.5, 5.0, 6.25, 10.0, 12.5, 20.0, 25.0, 50.0]
STEP_LIST = ["%.2f kHz" % x for x in STEPS]
STEP_10HZ = [int(x * 100) for x in STEPS]

SQUELCH_LIST = ["%d" % x for x in range(0, 10)]
SAVE_LIST = ["OFF", "1:1", "1:2", "1:3", "1:4"]
VOX_LIST = ["OFF"] + ["%d" % x for x in range(1, 11)]
BACKLIGHT_LIST = ["OFF"] + ["%d" % x for x in range(1, 11)]
TOT_LIST = ["%d s" % x for x in range(15, 601, 15)] + ["OFF"]
VOICE_LIST = ["OFF", "English", "Chinese"]
DTMF_ST_LIST = ["OFF", "Keypad side tone", "ANI side tone",
                "Keypad + ANI side tone"]
SCAN_LIST = ["Time (TO)", "Carrier (CO)", "Search (SE)"]
PTT_DELAY_LIST = ["%d" % x for x in range(0, 51)]
DISPLAY_LIST = ["CH", "CH + Name"]
ALARM_LIST = ["Site", "Tone", "Code"]
OFF_ON_LIST = ["OFF", "ON"]
POWERON_LIST = ["Full screen", "Message", "Voltage"]
WORK_MODE_LIST = ["Frequency (VFO)", "Channel"]
SFTD_LIST = ["OFF", "+", "-"]
VFO_POWER_LIST = ["High", "Low"]
VFO_BW_LIST = ["Wide", "Narrow"]
DTMF_TIME_LIST = ["%d ms" % x for x in range(50, 501, 10)]
RPT_NOISE_LIST = ["OFF"] + ["%d ms" % x for x in range(100, 1001, 100)]

# Calibration area. The factory CPS never reads or writes anything above
# 0x3C40; these tables were found by comparing factory and modified images.
# (address, length, key, label, identified)
CAL_TABLES = (
    (0x3F00, 16, "vhf_high_pwr", "VHF high power", True),
    (0x3F40, 16, "vhf_low_pwr", "VHF low power", True),
    (0x3E80, 16, "uhf_high_pwr", "UHF high power", True),
    (0x3EA0, 16, "uhf_low_pwr", "UHF low power", True),
    (0x3FAA, 6, "batt_tbl", "Battery voltage thresholds", True),
    (0x3EB0, 16, "tbl_3eb0", "UHF per-slice table, no effect on TX "
     "audio or power (tested); maybe RX tuning", False),
    (0x3F60, 10, "squelch_tbl",
     "Squelch thresholds, both bands (higher = needs stronger signal)",
     True),
    (0x3F70, 16, "tbl_3f70", "10-entry table", False),
    (0x3F80, 16, "tbl_3f80",
     "Rising 9-step table, no visible effect on wide/narrow squelch "
     "or RSSI meter (tested)", False),
    (0x3F90, 16, "tbl_3f90", "16-entry table, no effect on TX audio "
     "or power (tested)", False),
    (0x3FA0, 10, "tbl_3fa0", "Misc bytes", False),
    (0x3FCA, 6, "tbl_3fca", "Bytes after the band limits", False),
    (0x3FE0, 16, "tbl_3fe0", "16-entry table, no effect on TX audio "
     "or power (tested)", False),
)


# Frequency slices of the per-frequency tables, fixed in the firmware
# (measured with a wattmeter: entry n covers start + n*step MHz). Not
# configurable: 0x3FA7 (= 200) was tested and does not move them.
# VHF: 3 MHz slices from 130 MHz. 210-320 band: 10 MHz slices from 200 MHz.
CAL_SLICES = {
    "vhf_high_pwr": (130, 3),
    "vhf_low_pwr": (130, 3),
    "uhf_high_pwr": (200, 10),
    "uhf_low_pwr": (200, 10),
    "tbl_3eb0": (200, 10),
}

# Names for individual calibration bytes. Battery bytes: raw value is
# about 20.7 x battery volts (measured with a bench supply; the radio has
# a 3-segment battery icon and never powers itself off, even at 4 V).
# Once TX is inhibited it stays latched until the voltage rises back
# above the warning level. The TX inhibit is measured under TX load, so
# it does not follow the 20.7/V scale exactly.
CAL_LABELS = {
    0x3FAA: "TX inhibit, checked while transmitting (factory 0x70 "
            "blocks TX below ~5.8 V; measured)",
    0x3FAB: "Low-battery warning (icon blinks) and TX re-enable "
            "level, ~5.9 V (measured)",
    0x3FAC: "Battery icon 1st segment, ~6.3 V (measured)",
    0x3FAD: "Battery icon 2nd segment, ~6.9 V (measured)",
    0x3FAE: "Battery icon 3rd segment, ~7.8 V (measured)",
    0x3FAF: "Above full charge, ~8.6 V (no visible effect)",
    0x3FA7: "Unknown, 200; not the UHF slice start (tested)",
    0x3F60: "Squelch level 0 (always open)",
    0x3F61: "Squelch level 1, ~-100 dBm at 145 MHz",
    0x3F62: "Squelch level 2, ~-99 dBm at 145 MHz",
    0x3F63: "Squelch level 3, ~-99 dBm at 145 MHz",
    0x3F64: "Squelch level 4",
    0x3F65: "Squelch level 5, ~-98 dBm at 145 MHz",
    0x3F66: "Squelch level 6",
    0x3F67: "Squelch level 7, ~-94 dBm at 250 MHz",
    0x3F68: "Squelch level 8",
    0x3F69: "Squelch level 9, ~-81 dBm 145 / -84 dBm 250 MHz",
}


def _decode_tone(val):
    """Return (mode, value, polarity) from the radio's 16-bit tone"""
    val = int(val)
    if val in (0x0000, 0xFFFF):
        return "", None, None
    if val & 0xFF00 == 0:
        idx = val & 0xFF
        if 1 <= idx <= len(DTCS_CODES):
            return "DTCS", DTCS_CODES[idx - 1], "N"
        if len(DTCS_CODES) < idx <= 2 * len(DTCS_CODES):
            return "DTCS", DTCS_CODES[idx - len(DTCS_CODES) - 1], "R"
        LOG.warning("Unknown DCS index %i" % idx)
        return "", None, None
    if val & 0xFF == 0xFF:
        return "", None, None
    return "Tone", val / 10.0, None


def _encode_tone(mode, value, pol):
    if mode == "Tone":
        return int(round(value * 10))
    elif mode == "DTCS":
        idx = DTCS_CODES.index(value) + 1
        if pol == "R":
            idx += len(DTCS_CODES)
        return idx
    return 0x0000


def _tone_options():
    opts = ["OFF"] + ["%.1f" % t for t in chirp_common.TONES]
    opts += ["D%03dN" % c for c in DTCS_CODES]
    opts += ["D%03dI" % c for c in DTCS_CODES]
    return opts


def _tone_to_str(val):
    mode, value, pol = _decode_tone(val)
    if mode == "Tone":
        return "%.1f" % value
    elif mode == "DTCS":
        return "D%03d%s" % (value, "I" if pol == "R" else "N")
    return "OFF"


def _str_to_tone(s):
    if s == "OFF":
        return 0x0000
    if s.startswith("D"):
        return _encode_tone("DTCS", int(s[1:4]),
                            "R" if s.endswith("I") else "N")
    return _encode_tone("Tone", float(s), None)


def _is_bcd(data):
    return all((b >> 4) <= 9 and (b & 0xF) <= 9 for b in data)


@directory.register
class KGUV862Radio(chirp_common.CloneModeRadio,
                   chirp_common.ExperimentalRadio):
    """Wouxun KG-UV86"""
    VENDOR = "Wouxun"
    MODEL = "KG-UV86"
    BAUD_RATE = 9600
    _querymodel = b'\x50\xbb\xff\x20\x12\xb6\x25'
    _model = b'\xAA\x30\x76\x04\x00\x05\x20\xDD'

    # Fallback ranges, only used if the limits block can't be parsed
    _default_limits = (136, 175, 210, 310)

    @classmethod
    def get_prompts(cls):
        rp = chirp_common.RadioPrompts()
        rp.experimental = (
            'This driver is experimental. USE AT YOUR OWN RISK.\n\n'
            'Download from the radio and save an unmodified copy of the '
            'image before making any change.')
        rp.pre_upload = (
            'The upload writes the whole 16 KiB EEPROM, including the '
            'calibration area (band limits and power tables). Make sure '
            'you have a backup of the original image.')
        return rp

    # ------------------------------------------------------------------
    # Serial protocol (unchanged from the working download code)
    # ------------------------------------------------------------------

    def _identify(self):
        self.pipe.write(self._querymodel)
        self.pipe.read(1)
        self.pipe.read(1)
        self.pipe.write(b'\x02')
        resp = self.pipe.read(8)
        if resp != self._model:
            raise errors.RadioError("I can't talk to this model (%s)" %
                                    util.hexprint(resp))
        self.pipe.write(b'\x06')
        self.pipe.read(1)
        self.pipe.read(1)

    def _status(self, cur, msg):
        if self.status_fn:
            status = chirp_common.Status()
            status.cur = cur
            status.max = MEM_SIZE
            status.msg = msg
            self.status_fn(status)

    def _do_download(self, start, end, blocksize):
        image = b""
        for i in range(start, end, blocksize):
            if i == start:
                cmd = struct.pack(">cHB", b"\x53", i, blocksize)
            else:
                cmd = struct.pack(">ccHB", b"\x06", b"\x53", i, blocksize)

            LOG.debug(util.hexprint(cmd))
            self.pipe.write(cmd)
            length = len(cmd) + blocksize
            resp = self.pipe.read(length)
            if len(resp) != length:
                LOG.debug(util.hexprint(resp))
                raise errors.RadioError(
                    "Failed to read full block at 0x%04x (%i!=%i)" %
                    (i, len(resp), length))
            image += resp[len(cmd):]
            self._status(i, "Cloning from radio")

        return memmap.MemoryMapBytes(image)

    def _do_upload(self, start, end, blocksize):
        for i in range(start, end, blocksize):
            cmd = struct.pack(">cHB", b"\x58", i, blocksize)
            chunk = self.get_mmap()[i:i + blocksize]
            self.pipe.write(cmd + chunk)
            LOG.debug(util.hexprint(cmd + chunk))

            ack = self.pipe.read(1)
            if ack != b"\x06":
                raise errors.RadioError(
                    "Radio did not ack block at 0x%04x" % i)
            self._status(i, "Cloning to radio")

    def sync_in(self):
        try:
            self._identify()
            self._mmap = self._do_download(0x0000, MEM_SIZE, BLOCK_SIZE)
        except errors.RadioError:
            raise
        except Exception as e:
            LOG.exception("Download failed")
            raise errors.RadioError(
                "Failed to communicate with radio: %s" % e)
        self.process_mmap()

    def sync_out(self):
        try:
            self._identify()
            self._do_upload(0x0000, MEM_SIZE, BLOCK_SIZE)
        except errors.RadioError:
            raise
        except Exception as e:
            LOG.exception("Upload failed")
            raise errors.RadioError(
                "Failed to communicate with radio: %s" % e)

    def process_mmap(self):
        # Older dumps read 0x0000-0xFF00, which is the 16 KiB EEPROM
        # repeated four times. Keep only the real EEPROM.
        data = self._mmap.get_packed()
        if len(data) > MEM_SIZE:
            self._mmap = memmap.MemoryMapBytes(data[:MEM_SIZE])
        self._memobj = bitwise.parse(_MEM_FORMAT, self._mmap)

    @classmethod
    def match_model(cls, filedata, filename):
        if len(filedata) not in (MEM_SIZE, 0xFF00):
            return False
        lim = filedata[0x3FC1:0x3FC5] + filedata[0x3FC6:0x3FCA]
        return _is_bcd(lim) and lim != b"\x00" * 8

    # ------------------------------------------------------------------
    # Band limits
    # ------------------------------------------------------------------

    def _get_limits(self):
        """Return (vhf_start, vhf_stop, uhf_start, uhf_stop) in MHz"""
        try:
            lim = self._memobj.limits
            vals = (int(lim.vhf_start), int(lim.vhf_stop),
                    int(lim.uhf_start), int(lim.uhf_stop))
            if vals[0] < vals[1] <= vals[2] < vals[3]:
                return vals
            LOG.warning("Implausible band limits %s, using defaults" %
                        str(vals))
        except Exception:
            LOG.exception("Failed to parse band limits")
        return self._default_limits

    def _get_bands(self):
        # Both limits are exclusive at the top: with the factory "310"
        # the radio refuses to transmit at 310.000 MHz (tested). Note the
        # factory CPS wrongly allowed up to 310.99 MHz.
        vs, ve, us, ue = self._get_limits()
        return [(vs * 1000000, ve * 1000000),
                (us * 1000000, ue * 1000000)]

    def _in_bands(self, freq):
        for lo, hi in self._get_bands():
            if lo <= freq < hi:
                return True
        return False

    # ------------------------------------------------------------------
    # Channels
    # ------------------------------------------------------------------

    def get_features(self):
        rf = chirp_common.RadioFeatures()
        rf.has_settings = True
        rf.has_bank = False
        rf.has_ctone = True
        rf.has_rx_dtcs = True
        rf.has_cross = True
        rf.has_tuning_step = False
        rf.can_odd_split = True
        rf.valid_tmodes = ["", "Tone", "TSQL", "DTCS", "Cross"]
        rf.valid_cross_modes = [
            "Tone->Tone",
            "Tone->DTCS",
            "DTCS->Tone",
            "DTCS->",
            "->Tone",
            "->DTCS",
            "DTCS->DTCS",
        ]
        rf.valid_modes = ["FM", "NFM"]
        rf.valid_power_levels = POWER_LEVELS
        rf.valid_duplexes = ["", "-", "+", "split", "off"]
        rf.valid_skips = ["", "S"]
        rf.valid_dtcs_codes = list(DTCS_CODES)
        rf.valid_characters = chirp_common.CHARSET_ASCII
        rf.valid_name_length = 6
        rf.valid_tuning_steps = STEPS
        rf.memory_bounds = (1, NUM_CHANNELS)
        if getattr(self, "_memobj", None) is not None:
            rf.valid_bands = self._get_bands()
        else:
            vs, ve, us, ue = self._default_limits
            rf.valid_bands = [(vs * 1000000, ve * 1000000),
                              (us * 1000000, ue * 1000000)]
        return rf

    def get_raw_memory(self, number):
        return "%s\n%s" % (repr(self._memobj.memory[number - 1]),
                           repr(self._memobj.names[number - 1]))

    @staticmethod
    def _is_empty(_mem):
        return _mem.get_raw()[0] == 0xFF

    def get_memory(self, number):
        _mem = self._memobj.memory[number - 1]
        _nam = self._memobj.names[number - 1]

        mem = chirp_common.Memory()
        mem.number = number

        if self._is_empty(_mem):
            mem.empty = True
            return mem

        mem.freq = int(_mem.rxfreq) * 10

        if _mem.txfreq.get_raw() == b"\xFF\xFF\xFF\xFF":
            mem.duplex = "off"
            mem.offset = 0
        else:
            txfreq = int(_mem.txfreq) * 10
            if txfreq == mem.freq:
                mem.duplex = ""
                mem.offset = 0
            elif abs(txfreq - mem.freq) > 70000000:
                mem.duplex = "split"
                mem.offset = txfreq
            elif txfreq > mem.freq:
                mem.duplex = "+"
                mem.offset = txfreq - mem.freq
            else:
                mem.duplex = "-"
                mem.offset = mem.freq - txfreq

        txtone = _decode_tone(_mem.txtone)
        rxtone = _decode_tone(_mem.rxtone)
        chirp_common.split_tone_decode(mem, txtone, rxtone)

        mem.power = POWER_LEVELS[1 if _mem.lowpower else 0]
        mem.mode = "FM" if _mem.wide else "NFM"
        mem.skip = "" if _mem.scan else "S"

        name = ""
        for c in _nam.name:
            c = int(c)
            if c == 0xFF or c == 0x00:
                break
            name += chr(c) if 0x20 <= c < 0x7F else " "
        mem.name = name.rstrip()

        mem.extra = RadioSettingGroup("extra", "Extra")

        rs = RadioSetting("bcl", "Busy Channel Lockout",
                          RadioSettingValueBoolean(bool(_mem.bcl)))
        mem.extra.append(rs)

        rs = RadioSetting("pttid", "PTT-ID",
                          RadioSettingValueList(
                              PTTID_LIST,
                              current_index=int(_mem.pttid)))
        mem.extra.append(rs)

        scode = min(int(_mem.scode), len(SCODE_LIST) - 1)
        rs = RadioSetting("scode", "Signal Code",
                          RadioSettingValueList(SCODE_LIST,
                                                current_index=scode))
        mem.extra.append(rs)

        return mem

    def set_memory(self, mem):
        _mem = self._memobj.memory[mem.number - 1]
        _nam = self._memobj.names[mem.number - 1]

        if mem.empty:
            _mem.set_raw(b"\xFF" * 16)
            _nam.set_raw(b"\xFF" * 16)
            return

        if self._is_empty(_mem):
            # Same defaults the factory CPS uses for a new channel
            _mem.set_raw(b"\x00" * 16)
            _mem.scan = True
            _mem.wide = True

        _mem.rxfreq = int(mem.freq / 10)
        if mem.duplex == "off":
            _mem.txfreq.fill_raw(b"\xFF")
        elif mem.duplex == "split":
            _mem.txfreq = int(mem.offset / 10)
        elif mem.duplex == "+":
            _mem.txfreq = int((mem.freq + mem.offset) / 10)
        elif mem.duplex == "-":
            _mem.txfreq = int((mem.freq - mem.offset) / 10)
        else:
            _mem.txfreq = int(mem.freq / 10)

        ((txmode, txval, txpol),
         (rxmode, rxval, rxpol)) = chirp_common.split_tone_encode(mem)
        _mem.txtone = _encode_tone(txmode, txval, txpol)
        _mem.rxtone = _encode_tone(rxmode, rxval, rxpol)

        _mem.lowpower = mem.power == POWER_LEVELS[1]
        _mem.wide = mem.mode != "NFM"
        _mem.scan = mem.skip != "S"

        _nam.set_raw(b"\xFF" * 16)
        for i, c in enumerate(mem.name.rstrip()[:6]):
            _nam.name[i] = ord(c)

        for setting in mem.extra:
            name = setting.get_name()
            if name == "bcl":
                _mem.bcl = bool(setting.value.get_value())
            elif name == "pttid":
                _mem.pttid = PTTID_LIST.index(str(setting.value.get_value()))
            elif name == "scode":
                _mem.scode = SCODE_LIST.index(str(setting.value.get_value()))

    def validate_memory(self, mem):
        msgs = super().validate_memory(mem)
        if mem.empty or mem.duplex in ("", "off"):
            return msgs
        if mem.duplex == "split":
            txfreq = mem.offset
        elif mem.duplex == "+":
            txfreq = mem.freq + mem.offset
        else:
            txfreq = mem.freq - mem.offset
        if not self._in_bands(txfreq):
            msgs.append(chirp_common.ValidationWarning(
                "TX frequency %s is outside the radio's band limits; "
                "the radio will not transmit on it" %
                chirp_common.format_freq(txfreq)))
        return msgs

    # ------------------------------------------------------------------
    # Settings helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _list_setting(name, label, options, obj, attr):
        cur = int(getattr(obj, attr))
        if cur >= len(options):
            LOG.debug("%s: raw value %i out of range, showing %s" %
                      (name, cur, options[-1]))
            cur = len(options) - 1
        rs = RadioSetting(name, label,
                          RadioSettingValueList(options, current_index=cur))

        def apply(setting, obj, attr, options):
            setattr(obj, attr, options.index(str(setting.value.get_value())))
        rs.set_apply_callback(apply, obj, attr, options)
        return rs

    @staticmethod
    def _bool_setting(name, label, obj, attr):
        rs = RadioSetting(name, label,
                          RadioSettingValueBoolean(bool(getattr(obj, attr))))

        def apply(setting, obj, attr):
            setattr(obj, attr, 1 if bool(setting.value.get_value()) else 0)
        rs.set_apply_callback(apply, obj, attr)
        return rs

    @staticmethod
    def _byte_array_settings(group, prefix, label, arr):
        for i in range(len(arr)):
            rs = RadioSetting("%s_%i" % (prefix, i), "%s %i" % (label, i),
                              RadioSettingValueInteger(0, 255, int(arr[i])))

            def apply(setting, arr, i):
                arr[i] = int(setting.value.get_value())
            rs.set_apply_callback(apply, arr, i)
            group.append(rs)

    # ------------------------------------------------------------------
    # Settings
    # ------------------------------------------------------------------

    def _basic_settings(self, grp):
        _s = self._memobj.settings
        L = self._list_setting
        B = self._bool_setting

        grp.append(L("squelch", "Squelch level", SQUELCH_LIST,
                     _s, "squelch"))
        grp.append(L("save_mode", "Battery save", SAVE_LIST,
                     _s, "save_mode"))
        grp.append(L("vox", "VOX", VOX_LIST, _s, "vox"))
        grp.append(L("auto_backlight", "Auto backlight", BACKLIGHT_LIST,
                     _s, "auto_backlight"))
        grp.append(L("tot", "Time-out timer", TOT_LIST, _s, "tot"))
        grp.append(L("voice", "Voice prompts", VOICE_LIST, _s, "voice"))
        grp.append(B("beep", "Key beep", _s, "beep"))
        grp.append(L("scan_mode", "Scan mode", SCAN_LIST, _s, "scan_mode"))
        grp.append(B("bcl", "Busy channel lockout (global)", _s, "bcl"))
        grp.append(B("auto_lock", "Auto keypad lock", _s, "auto_lock"))
        grp.append(B("keypad_lock", "Keypad locked", _s, "keypad_lock"))
        grp.append(L("ch_b_display", "Channel display mode",
                     DISPLAY_LIST, _s, "ch_b_display"))
        grp.append(L("poweron_display", "Power-on display", POWERON_LIST,
                     _s, "poweron_display"))
        grp.append(L("roger", "Roger beep", OFF_ON_LIST, _s, "roger"))
        grp.append(L("tail_noise_clear", "Squelch tail elimination",
                     OFF_ON_LIST, _s, "tail_noise_clear"))
        grp.append(L("alarm_mode", "Alarm mode", ALARM_LIST,
                     _s, "alarm_mode"))
        grp.append(B("alarm_sound", "Alarm sound", _s, "alarm_sound"))
        grp.append(B("fm_radio", "FM broadcast radio enabled",
                     _s, "fm_radio"))
        grp.append(B("switch_mode_enable",
                     "Allow switching VFO/channel mode",
                     _s, "switch_mode_enable"))

        # Work mode: the CPS writes it to two places (offset 8 and 12 of
        # the 0x1E40 row) and reads it back from offset 12.
        cur = 1 if int(_s.work_mode) & 1 else 0
        rs = RadioSetting("work_mode", "Work mode",
                          RadioSettingValueList(WORK_MODE_LIST,
                                                current_index=cur))

        def apply_work_mode(setting, obj):
            val = WORK_MODE_LIST.index(str(setting.value.get_value()))
            obj.work_mode = val
            obj.work_mode_mirror = val
        rs.set_apply_callback(apply_work_mode, _s)
        grp.append(rs)

    def _vfo_settings(self, sub, index):
        # The UV86 has a single VFO. The factory CPS only shows the second
        # VFO record (0x1F20, its "B" fields); the first one (0x1F00) is a
        # leftover of the shared template and is preserved but not shown.
        _v = self._memobj.vfo[index]

        vs, ve, us, ue = self._get_limits()
        fmin = float(vs)
        fmax = ue - 0.00001

        digits = [int(d) for d in _v.freq]
        if all(d <= 9 for d in digits):
            freq = int("".join("%i" % d for d in digits)) / 100000.0
        else:
            freq = fmin
        freq = min(max(freq, fmin), fmax)
        rs = RadioSetting("vfo%i_freq" % index, "Frequency (MHz)",
                          RadioSettingValueFloat(fmin, fmax, freq,
                                                 0.00001, 5))

        def apply_freq(setting, obj, uhf_start):
            f = float(setting.value.get_value())
            val = int(round(f * 100000))
            # Like the CPS, round down to a multiple of the VFO step
            step = STEP_10HZ[min(int(obj.step), len(STEP_10HZ) - 1)]
            val -= val % step
            for i, d in enumerate("%08d" % val):
                obj.freq[i] = int(d)
            obj.band = 1 if f >= uhf_start else 0
        rs.set_apply_callback(apply_freq, _v, us)
        sub.append(rs)

        if _v.offset.get_raw()[3] == 0xFF:
            offset = 0.0
        else:
            offset = int(_v.offset) / 100000.0
        offset = min(offset, 99.99999)
        rs = RadioSetting("vfo%i_offset" % index, "Offset (MHz)",
                          RadioSettingValueFloat(0, 99.99999, offset,
                                                 0.00001, 5))

        def apply_offset(setting, obj):
            obj.offset = int(round(float(setting.value.get_value()) * 100000))
        rs.set_apply_callback(apply_offset, _v)
        sub.append(rs)

        sub.append(self._list_setting("vfo%i_sftd" % index,
                                      "Shift direction", SFTD_LIST,
                                      _v, "sftd"))

        for attr, tlabel in (("rxtone", "RX tone (decode)"),
                             ("txtone", "TX tone (encode)")):
            opts = _tone_options()
            cur = _tone_to_str(getattr(_v, attr))
            if cur not in opts:
                opts.insert(1, cur)
            rs = RadioSetting("vfo%i_%s" % (index, attr), tlabel,
                              RadioSettingValueList(
                                  opts, current_index=opts.index(cur)))

            def apply_tone(setting, obj, attr):
                val = str(setting.value.get_value())
                setattr(obj, attr, _str_to_tone(val))
            rs.set_apply_callback(apply_tone, _v, attr)
            sub.append(rs)

        sub.append(self._list_setting("vfo%i_step" % index, "Step",
                                      STEP_LIST, _v, "step"))
        sub.append(self._list_setting("vfo%i_scode" % index, "Signal code",
                                      SCODE_LIST, _v, "scode"))
        sub.append(self._list_setting("vfo%i_power" % index, "TX power",
                                      VFO_POWER_LIST, _v, "lowpower"))
        sub.append(self._list_setting("vfo%i_bw" % index, "Bandwidth",
                                      VFO_BW_LIST, _v, "narrow"))

    def _dtmf_settings(self, grp):
        _ani = self._memobj.ani

        def decode(arr):
            out = ""
            for c in arr:
                c = int(c)
                if c >= len(DTMF_CHARS):
                    break
                out += DTMF_CHARS[c]
            return out

        def apply_code(setting, arr):
            code = str(setting.value.get_value()).strip()
            for i in range(len(arr)):
                arr[i] = DTMF_CHARS.index(code[i]) if i < len(code) \
                    else 0xFF

        for i, grp_ in enumerate(self._memobj.dtmf_groups):
            val = RadioSettingValueString(0, 6, decode(grp_.code), False)
            val.set_charset(DTMF_CHARS)
            rs = RadioSetting("dtmf_group_%i" % i,
                              "Encoder group %X" % (i + 1), val)
            rs.set_apply_callback(apply_code, grp_.code)
            grp.append(rs)

        val = RadioSettingValueString(0, 6, decode(_ani.ani_code), False)
        val.set_charset(DTMF_CHARS)
        rs = RadioSetting("ani_code", "ANI code", val)
        rs.set_apply_callback(apply_code, _ani.ani_code)
        grp.append(rs)

        grp.append(self._bool_setting("ani_on_press", "Send ANI on PTT press",
                                      _ani, "ani_on_press"))
        grp.append(self._bool_setting("ani_on_release",
                                      "Send ANI on PTT release",
                                      _ani, "ani_on_release"))
        grp.append(self._list_setting("dtmf_on_time", "DTMF speed (on time)",
                                      DTMF_TIME_LIST, _ani, "dtmf_on_time"))
        grp.append(self._list_setting("dtmf_off_time",
                                      "DTMF speed (off time)",
                                      DTMF_TIME_LIST, _ani, "dtmf_off_time"))

        _s = self._memobj.settings
        grp.append(self._list_setting("dtmf_sidetone", "DTMF side tone",
                                      DTMF_ST_LIST, _s, "dtmf_sidetone"))
        grp.append(self._list_setting("pttid", "PTT-ID (global)",
                                      PTTID_LIST, _s, "pttid"))
        grp.append(self._list_setting("ptt_delay", "PTT-ID delay",
                                      PTT_DELAY_LIST, _s, "ptt_delay"))

    def _poweron_settings(self, grp):
        _msg = self._memobj.poweron_msg

        def filt(s):
            return "".join(c if 0x20 <= ord(c) < 0x7F else " "
                           for c in str(s)).rstrip()

        def apply_line(setting, obj, attr):
            setattr(obj, attr, str(setting.value.get_value()).ljust(7)[:7])

        for attr, label in (("line1", "Power-on message line 1"),
                            ("line2", "Power-on message line 2")):
            rs = RadioSetting("poweron_%s" % attr, label,
                              RadioSettingValueString(
                                  0, 7, filt(getattr(_msg, attr)), False))
            rs.set_apply_callback(apply_line, _msg, attr)
            grp.append(rs)

    def _limit_settings(self, grp):
        _lim = self._memobj.limits
        for attr, label in (("vhf_start", "VHF lower limit (MHz)"),
                            ("vhf_stop",
                             "VHF upper limit (MHz, first blocked MHz)"),
                            ("uhf_start", "UHF lower limit (MHz)"),
                            ("uhf_stop",
                             "UHF upper limit (MHz, first blocked MHz)")):
            try:
                cur = int(getattr(_lim, attr))
            except Exception:
                cur = 0
            rs = RadioSetting("limit_%s" % attr, label,
                              RadioSettingValueInteger(0, 999, cur))

            def apply_limit(setting, obj, attr):
                setattr(obj, attr, int(setting.value.get_value()))
            rs.set_apply_callback(apply_limit, _lim, attr)
            grp.append(rs)

    def _cal_ref(self, addr):
        """Return (array, index) for a byte in the calibration area"""
        m = self._memobj
        if 0x3E80 <= addr < 0x3FC0:
            return m.cal_lo, addr - 0x3E80
        if 0x3FCA <= addr < 0x3FD0:
            return m.limits.unknown10, addr - 0x3FCA
        if 0x3FD0 <= addr < 0x4000:
            return m.cal_hi, addr - 0x3FD0
        raise IndexError("No calibration mapping for 0x%04X" % addr)

    def _calibration_settings(self, ident, unident):
        for addr, length, key, label, ident_ok in CAL_TABLES:
            sub = RadioSettingGroup(key, "%s (0x%04X)" % (label, addr))
            (ident if ident_ok else unident).append(sub)
            for i in range(length):
                a = addr + i
                cal, idx = self._cal_ref(a)
                name = CAL_LABELS.get(a)
                if name is None and key in CAL_SLICES:
                    start, step = CAL_SLICES[key]
                    lo = start + step * i
                    name = "Slice %i, %i-%.2f MHz" % (i, lo, lo + step - 0.01)
                elif name is None:
                    name = "Entry %i" % i
                rs = RadioSetting("cal_%04x" % a,
                                  "%s (0x%04X)" % (name, a),
                                  RadioSettingValueInteger(0, 255,
                                                           int(cal[idx])))

                def apply(setting, cal, idx):
                    cal[idx] = int(setting.value.get_value())
                rs.set_apply_callback(apply, cal, idx)
                sub.append(rs)

    def _hidden_settings(self, grp):
        """Fields the factory CPS reads and writes back unchanged but does
        not show for the UV86. They come from the CPS's shared Senhaix/KDH
        settings template; whether the UV86 firmware honours them is not
        confirmed. Template fields that don't apply to the UV86 (dual watch
        0x1E27/0x1E42, channel A display 0x1E35, backlight colours
        0x1E3D-0x1E3F, PTT mode 0x1E3A) are left out on purpose but are
        still preserved on upload."""
        _s = self._memobj.settings
        L = self._list_setting
        B = self._bool_setting

        grp.append(B("menu_enable", "Menu enabled", _s, "menu_enable"))
        grp.append(B("reset_enable", "Reset from menu enabled",
                     _s, "reset_enable"))
        grp.append(L("rpt_noise_clear",
                     "Repeater squelch tail elimination",
                     RPT_NOISE_LIST, _s, "rpt_noise_clear"))
        grp.append(L("rpt_noise_detect",
                     "Repeater squelch tail detection delay",
                     RPT_NOISE_LIST, _s, "rpt_noise_detect"))

    def get_settings(self):
        basic = RadioSettingGroup("basic", "Basic Settings")
        vfo = RadioSettingGroup("vfo", "VFO")
        dtmf = RadioSettingGroup("dtmf", "DTMF / ANI")
        other = RadioSettingGroup("poweron", "Power-On Message")
        hidden = RadioSettingGroup(
            "hidden", "Extra Settings (not shown by factory CPS)")
        limits = RadioSettingGroup("limits",
                                   "Band Limits (USE AT YOUR OWN RISK)")
        calib = RadioSettingGroup("calibration",
                                  "Calibration (USE AT YOUR OWN RISK)")
        unident = RadioSettingGroup(
            "unidentified",
            "Unidentified Calibration Tables (EXPERIMENTAL)")

        self._basic_settings(basic)
        self._vfo_settings(vfo, 1)
        self._dtmf_settings(dtmf)
        self._poweron_settings(other)
        self._hidden_settings(hidden)
        self._limit_settings(limits)
        self._calibration_settings(calib, unident)

        return RadioSettings(basic, vfo, dtmf, other, hidden, limits,
                             calib, unident)

    def set_settings(self, settings):
        for element in settings:
            if not isinstance(element, RadioSetting):
                self.set_settings(element)
                continue
            if not element.changed():
                continue
            try:
                if element.has_apply_callback():
                    LOG.debug("Applying %s = %s" %
                              (element.get_name(), element.value))
                    element.run_apply_callback()
                else:
                    LOG.warning("No handler for setting %s" %
                                element.get_name())
            except Exception:
                LOG.exception("Failed to apply %s" % element.get_name())
                raise
