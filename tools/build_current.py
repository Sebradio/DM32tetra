#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 lyra XE1POC
"""Build the DM-32UV firmware: RadioFoundry at a pinned public commit plus the patches in integration/current (the DM32
fork: mode row with AM, extended RX, digital monitor on P25/NXDN, AES-256 for P25/NXDN). Never opens a radio and never
fetches the AMBE codec.

    python3 tools/build_current.py [--tree build/current] [--cross PREFIX] [--jobs N]
                                   [--lang zh fr] [--default-lang zh]

The image is TREE/build/dm32/rfoundry_dm32.bin; package it with TREE/tools/release.py.
"""
import argparse
import os
import shutil
from pathlib import Path
import subprocess
import tempfile
import shlex

ROOT = Path(__file__).resolve().parents[1]
PIN = 'e89121e97a314f0ddd0475f848713ba10710d7db'
UPSTREAM = 'https://github.com/RadioFoundry/RadioFoundry.git'
PATCH_DIR = ROOT / 'integration/current'
VARIANT_DIR = ROOT / 'integration/variants'
RELEASE_VARIANTS = ('full', 'multimode', 'dmr-fm')
SIGNAL_MODULES = {'monitor-scan': 'MONITOR_SCAN', 'cw': 'CW'}
OPTIONAL_MODULES = {
	'aprs': 'APRS', 'dstar': 'DSTAR', 'm17': 'M17', 'mdc1200': 'MDC1200',
	'nxdn': 'NXDN', 'p25': 'P25', 'rssi-graph': 'RSSI_GRAPH', 'ysf': 'YSF',
	**SIGNAL_MODULES, 'satellite': 'SATELLITE_TLE',
}
EXPERIMENTAL_MODULES = {'monitor-scan': 'MONITOR_SCAN', 'cw': 'CW', 'satellite': 'SATELLITE_TLE'}
# UI catalogs that have a CONFIG_LANG_<CODE> switch. English is always built in and needs no switch.
LANGUAGES = {'es': 'ES', 'it': 'IT', 'fr': 'FR', 'zh': 'ZH'}
LANGUAGE_CODES = ('en', *LANGUAGES)


def language_codes(value):
	"""One --lang word: a code or several codes separated by commas or spaces."""
	codes = [code for code in value.replace(',', ' ').split() if code]
	if not codes:
		raise argparse.ArgumentTypeError('expected a language code: ' + ', '.join(LANGUAGE_CODES))
	unknown = [code for code in codes if code not in LANGUAGE_CODES]
	if unknown:
		raise argparse.ArgumentTypeError('unknown language %s: choose from %s'
		                                 % (', '.join(unknown), ', '.join(LANGUAGE_CODES)))
	return codes


PATCHES = (
	'base.patch', 'channel-aes-ysf.patch', 'vfo-rx-bands.patch', 'ysf-tx-pcm.patch',
	'ysf-vfo-identity.patch',
	'vfo-digital.patch',
	'dmr-motorola-privacy.patch',
	'digital-repeater-interop.patch',
	'ysf-dn-narrow.patch',
	'ysf-group-dest.patch',
	'ysf-callsign-fich.patch',
	'fast-scan.patch',
	'unified-tx-splash.patch',
	'radiofoundry-660-audio-fifo.patch',
	# MDC-1200 ID on FM channels (the firmware, then the web editor); off unless CONFIG_MDC1200=y
	'mdc1200-ptt-id.patch',
	'mdc1200-decode.patch',
	'mdc1200-editor.patch',
	# Per-channel FM squelch, including an explicit always-open level 0
	'channel-squelch.patch',
	# Bulk Edit RX Only: apply to every selected row and close without a false Boolean error
	'rxonly-bulk-edit.patch',
	# Bulk Edit: keep Field and Value in labelled form rows, not underneath their selectors
	'bulk-edit-dialog.patch',
	# Quick menu: NAC/RAN/DG-ID and talk group/destination selectors on P25, NXDN and YSF channels
	'quick-digital-selectors.patch',
	# Host tests: the VFO AES flows need CONFIG_AIR_AES (the NoColor build has no air modes)
	'nocolor-aes-flows.patch',
	# DMR: channel-local recent activity, TX hang time, and correct burst-F PI for ARC4/AES late entry
	'dmr-activity-hang-late-entry.patch',
	# Tools: independent, persistent zone-scan dwell; FM 50 ms, digital at least 75 ms
	'zone-scan-speed.patch',
	# DMR scan: discard an unsynchronized carrier after 450 ms; valid sync keeps full late-entry time
	'dmr-scan-probe-speed.patch',
	# Air band AM: use stock's AM audio gain instead of FM's word, and restore FM on exit
	'am-airband-af-gain.patch',
	# P25: alternate the IMBE frame-sync bit through LDU1/LDU2, before FEC and AES
	'p25-imbe-sync.patch',
	# Zone scan: empty digital channels advance after 50 ms; signal probes stay unchanged
	'zone-digital-scan-50ms.patch',
	# Zone scan: 25 ms settle and empty-channel dwell; VFO and dual watch keep their timing
	'zone-scan-25ms.patch',
	# P25/YSF VW: calibrate the software IMBE microphone input to the reference encoder's level
	'p25-tx-voice-level.patch',
	# RadioFoundry #856: dual-watch DMR row fits the full color code beside the PTT pill
	'radiofoundry-856-dual-watch.patch',
	# NXDN dual watch: retain independent digital-monitor latches across same-mode retunes
	'nxdn-dual-monitor.patch',
	# YSF: receive the call's actual AMBE/IMBE mode and restore the configured TX voice path
	'ysf-cross-dt-rx.patch',
	# NXDN96: admit trunked RTCH voice; keep DMon on the selected channel and report its real state
	'nxdn-trunked-dmon.patch',
	# FD6818: clear the FM receive sub-audio on entering DMR; a toned FM channel left it keyed on every digital TX
	'digital-tx-subaudio-off.patch',
	# Codec 2 (LGPL-2.1, 3200 bit/s files only) and M17 stream voice as a per-channel mode; --no-m17 leaves it out
	'codec2-vendor.patch',
	'm17-mode.patch',
	# M17 TX: integer Codec 2 3200 analysis; reference floating-point RX and the 15 ms guard stay in place
	'm17-fixed-tx.patch',
	# DM-32UV: experimental FM RX through 1120 MHz, nine-digit GHz VFO entry, always RX-only
	'dm32-rx-1120.patch',
	# DM-32UV: optional extended RX in Tools, off until the owner enables it and persistent across restarts
	'dm32-rx-tools.patch',
	# CPS CSV: keep conventional NXDN channels as NXDN (rate, RAN and squelch), not FM
	'nxdn-csv-mode.patch',
	# P25 TX (and YSF VW, same voice path): 4:1 soft limiter above a 3/4-scale knee instead of hard clipping
	'p25-tx-limiter.patch',
	# User guide: the ninth VFO digit for GHz RX, and the Tools > RX past bands gate that refuses it while Off
	'vfo-ghz-entry-doc.patch',
	# RX past bands: every mode there (VFO and channels), and GHz channel records with a 0xA/0xB marker nibble
	'rx-ext-ghz-channels.patch',
	# NXDN48/NXDN96 Type-C trunking: follow voice grants, register and request calls on TX-enabled channels
	'nxdn-trunking.patch',
	# The APRS preset uses a new ID so saved Custom settings remain compatible.
	'aprs-brazil.patch',
	# Preserve Fusion channel settings in CSV and use the same deviation rule as the radio.
	'ysf-csv-mode.patch',
	'ysf-cps-deviation.patch',
	'ysf-csv-interop.patch',
	# Restore the selected channel's digital monitor before starting its modem.
	'dual-vfo-monitor.patch',
	'dual-air-monitor.patch',
	'dual-watch-dwell.patch',
	'battery-voltage.patch',
	'scan-carrier-and-persistence.patch',
	'broadcast-fm-scan.patch',
	'gps-position-format.patch',
	'dual-dmr-idle-activity.patch',
	'voice-privacy-indicators.patch',
	'large-channel-name.patch',
	'nxdn-800-diagnostics.patch',
	'issue76-dual-digital-busy.patch',
	'issue63-zone-dwell-observability.patch',
	'issue66-nxdn-dual-monitor-tests.patch',
	'issue26-gps-motion-freshness.patch',
	'issue75-aprs-brazil-menu.patch',
	'issue69-preserve-fusion-mode.patch',
	'issue51-voice-privacy-lock.patch',
	'issue54-ui-settings.patch',
	'issue54-startup-image.patch',
	'issue32-spanish-name-option.patch',
	'issue24-broadcast-fm-vfo.patch',
	'issue53-aes-bulk.patch',
	'issue61-p25-talkgroup.patch',
	'issue33-dmr-dial.patch',
	'issue50-tone-search.patch',
	'issue53-home-display.patch',
	'issue47-dmr-aes128.patch',
	'issue53-lrrp-position.patch',
	'issue61-p25-des.patch',
	'issue53-flasher-startup.patch',
	'issue41-nxdn-scrambler.patch',
	'issue61-des-combined-dropdown.patch',
	'issue53-clear-voice.patch',
	'issue53-zh-glyphs.patch',
	'issue76-dual-preserve-decoded-voice.patch',
	'issue29-p25-rx-wrap.patch',
	'remaining-user-features.patch',
	'dm32-ram-defaults.patch',
	'tier3-codeplug-rx.patch',
	'optional-access-pins.patch',
	# DM-32UV issue regressions: keep scan scheduling responsive and refresh FM, GPS and YSF receive state.
	'issue85-scan-watchdog.patch',
	'issue82-fm-squelch.patch',
	'issue81-gps-session.patch',
	'issue79-ysf-caller.patch',
	'issue80-display-cps.patch',
	'low-band-nfm.patch',
	'air-fm-capture-handoff.patch',
	'hrc7000-air-copy-recovery.patch',
	'dm32-tools-menu.patch',
	'issue79-ysf-channel-deviation.patch',
	'dm32-vfo-broadcast.patch',
	'ysf-caller-crc.patch',
)


def run(*args, cwd=None):
	command = [str(a) for a in args]
	if args[:2] == ('git', 'apply'):
		# The build tree is checked out with LF. Some overlay patches have CRLF in the repository.
		patch = Path(args[-1]).read_bytes().replace(b'\r\n', b'\n')
		subprocess.run([*command[:-1], '-'], input=patch, cwd=cwd, check=True)
	else:
		subprocess.run(command, cwd=cwd, check=True)


def out(*args, cwd=None):
	return subprocess.check_output([str(a) for a in args], cwd=cwd, text=True).strip()


def prepare(tree, dstar=False, data_rx=False):
	if not (tree / '.git').exists():
		tree.mkdir(parents=True, exist_ok=True)
		if any(tree.iterdir()):
			raise SystemExit(f'{tree} is not empty: choose a separate build tree')
		run('git', 'init', '-q', tree)
		run('git', 'config', 'core.autocrlf', 'false', cwd=tree)
		run('git', 'remote', 'add', 'origin', UPSTREAM, cwd=tree)
		run('git', 'fetch', '-q', '--depth=1', 'origin', PIN, cwd=tree)
		run('git', 'checkout', '-q', '--detach', PIN, cwd=tree)
	# Always from the pin: a tree left by an earlier build is reset, so the image is the patch's and nothing else
	if out('git', 'rev-parse', 'HEAD', cwd=tree) != PIN:
		raise SystemExit('%s is not at %s: remove it and build again' % (tree, PIN))
	run('git', 'reset', '-q', '--hard', PIN, cwd=tree)
	run('git', 'clean', '-q', '-fdx', '-e', 'build/', cwd=tree)
	for patch in PATCHES:
		run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-mode.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-channels.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-hotspot-routing.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-channel-editor.patch', cwd=tree)
		shutil.copytree(ROOT / 'src/dstar', tree / 'core/dstar')
	# This patch introduces the shared per-profile fit threshold consumed by
	# M17 and P25. It adds no D-STAR sources or enabled modes to lean builds.
	run('git', 'apply', '--binary', PATCH_DIR / 'dstar-gmsk-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'rssi-graph.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'scan-delay-monitor-fields.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-roger.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'scan-monitor-roger-tests.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-preset-stacks.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'mbe-q15-speed.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-voice-deadline.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-ysf-label.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-ysf-voice.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-ysf-quick-data-type.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-scan-limits-and-digital-sweep.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-fast-empty-scan.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'low-band-fm-bandwidth.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-quick-width.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-bench-tx-1p25m.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-am-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-auto-vfo-deviation.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-satcom-rx-memories.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'release-decode-captures.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'release-mmdvm-captures.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'release-decode-dstar.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'issue108-dstar-mic-gain.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue105-channel-tx-contact.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'fm-mdc-roger.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'signaling-tones.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue117-tx-mic-gain.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-color-startup-image.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'issue117-dstar-mic-gain-tests-docs.patch', cwd=tree)
	for name in RELEASE_VARIANTS[1:]:
		shutil.copyfile(VARIANT_DIR / (name + '.mk'), tree / 'config/variants' / (name + '.mk'))
	run('git', 'apply', '--binary', PATCH_DIR / 'issue120-module-config.patch', cwd=tree)
	for header in ('monitor_cw.h', 'monitor_session.h'):
		shutil.copyfile(ROOT / 'experimental/monitor-cw' / header, tree / 'core/radio' / header)
	for patch in ('monitor-scan-runtime.patch', 'issue120-cw-envelope.patch', 'issue120-monitor-cw-ui.patch',
	              'monitor-scan-air-validation.patch'):
		run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-kiss-tnc-afsk.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-scan-call-replay.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue121-aprs-dual-watch.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue119-tier3-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-tms-text-prefix.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue118-m17-voice-deadline.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue117-mic-gain-range.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'issue117-dstar-gain-range-test.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-fm-rx-squelch.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue130-scan-digital-monitor.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'issue133-dstar-pcm-preamp.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nearby-repeaters-aprs-frame.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'aprs-scope-waterfall.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'gps-list-mixed-rx.patch', cwd=tree)
	shutil.copyfile(ROOT / 'experimental/sonde/imet.h', tree / 'core/aprs/imet.h')
	if data_rx:
		shutil.copyfile(ROOT / 'experimental/data-rx/data_rx.h', tree / 'core/radio/data_rx.h')
	run('git', 'apply', '--binary', PATCH_DIR / 'imet-sonde-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue127-131-139-dmr.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue125-pin-migration.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'zone-priority-caller-display.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'scan-channel-number.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ui-zone-scratch.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-tx-destination.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-rx-id48.patch', cwd=tree)
	run('python3', ROOT / 'tools/adapt_portrait_ui.py', tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue-fixes-nov29.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C2', PATCH_DIR / 'satellite-tracking.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'monitor-dmr-control.patch', cwd=tree)
	# P25/NXDN: contact names for the called group; a late-entered trunked call keeps its grant's group; an NXDN
	# channel with no contact calls all (#155, #156)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue155-156-air-talk-names.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue159-radio-regressions.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'issue159-dstar-integration-tests.patch', cwd=tree)
	# Digital RX level "Auto": a gain for quiet decoded voice (DMR, NXDN, YSF, P25, M17, D-STAR)
	run('git', 'apply', '--binary', PATCH_DIR / 'digital-rx-auto-level.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'apply', '--binary', '--unidiff-zero', PATCH_DIR / 'issue159-chinese-translations.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'dmr-crc-diagnostics.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'm17-fixed-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn48-hotspot-interop.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue155-nxdn-rx-list.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'fm-mdc-ptt-default.patch', cwd=tree)
	# Dual watch: the selected VFO keeps its manual AM RX in the UI while the receiver is on the other channel (#166)
	run('git', 'apply', '--binary', PATCH_DIR / 'issue166-dual-watch-vfo-am.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vox-talkaround-nxdn-ran-only.patch', cwd=tree)
	# Keep live caller and destination names visible in monitored and Large Text Home layouts (#174).
	run('git', 'apply', '--binary', PATCH_DIR / 'issue174-home-caller.patch', cwd=tree)
	# Show M17 RX metadata, preserve scan stops, and expose D-STAR DV slow-data settings.
	run('git', 'apply', '--binary', PATCH_DIR / 'issue187-m17-rx-metadata.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'scan-dstar-am-ui.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-slow-data-tests.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'scan-dstar-translations.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'monitor-dmr-voice-without-lc.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-trunk-rx-groups.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'm17-hotspot-voice.patch', cwd=tree)
	# Retain received D-STAR text/positions and expose monitor toggle / scan skip on short or held keys.
	run('git', 'apply', '--binary', PATCH_DIR / 'dstar-rx-side-keys.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-rx-integration-tests.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'remove-diagnostic-logging.patch', cwd=tree)
	# Optional, persistent Classic visual style; no factory assets or codec material.
	run('git', 'apply', '--binary', PATCH_DIR / 'classic-ui.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C2', PATCH_DIR / 'classic-ui-multimode-followup.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'tools-visible-shortcuts.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'dec02-radio-cps.patch', cwd=tree)
	# M17 RX: the high-fidelity integer Codec 2 3200 decoder (CONFIG_M17_HIFI_DEC, on with M17), not the fixed-point
	# spectral synthesis: 18 dB SNR against the floating-point decoder instead of 5 to 6, full level, 19 KB more flash
	run('git', 'apply', '--binary', '-C2', PATCH_DIR / 'm17-codec2-hifi-decoder.patch', cwd=tree)
	# Debug link view section m17: the call heard, Codec 2's encode and decode times, the voice path counters
	run('git', 'apply', '--binary', PATCH_DIR / 'm17-debug-view.patch', cwd=tree)
	# MMDVM hotspot as an M17 modem (CONFIG_HOTSPOT_M17): host-coded frames on air, raw frames up, no FEC in the radio.
	# Its screen: M17, the CAN and the last call from each LSF; RX locks only on an LSF or a confirmed stream sync
	run('git', 'apply', '--binary', PATCH_DIR / 'hotspot-m17.patch', cwd=tree)
	# M17 '#' addresses: "#PARROT" is 40^9 plus base-40 of the up to 8 characters after the '#', sent and shown
	run('git', 'apply', '--binary', PATCH_DIR / 'm17-hash-address.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-dtmf-gnss-home-frequency.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-gps-bds-default.patch', cwd=tree)
	# RadioFoundry 108d464b (Spencer Fowler N4NQV): admit fast simplex replies.
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-simplex-echo.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-rx-iq-readback.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C2', PATCH_DIR / 'dec04-dm32-issue-fixes.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dec04-dstar-callsign.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C2', PATCH_DIR / 'compact-last-heard-callsigns.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'codeplug-general-identity.patch', cwd=tree)
	# Key editor contributed by javibri in #241, adapted to the current settings layout.
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-key-types.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-monitor-default.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'vfo-key-types-es.patch', cwd=tree)
	# Manual Type-C grants table contributed by javibri in #251.
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-trunk-table.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-trunk-table-es.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'home-monitor-ysf-cps.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'digital-speaker-eq.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'clone-roger-mode.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-return-ysf-frame-total.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-dtmf-mic.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C0', PATCH_DIR / 'ysf-auto-channel-deviation.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C0', PATCH_DIR / 'ysf-hotspot-deviation.patch', cwd=tree)
	# Orange text on black across Home and menus, compatible with older saved preferences.
	run('git', 'apply', '--binary', PATCH_DIR / 'black-orange-theme.patch', cwd=tree)
	# Optional D-STAR microphone tone, preserving the existing sound at Normal.
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-tx-eq.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C0', PATCH_DIR / 'ysf-hotspot-channel.patch', cwd=tree)
	# Privacy editor contributed on DM-32 issue 262.
	run('git', 'apply', '--binary', PATCH_DIR / 'channel-privacy-keys.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'channel-privacy-keys-es.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dec05-radio-fixes.patch', cwd=tree)
	# Tier III owns the system ID, granted slot and access; never send a conventional repeater wake-up.
	run('git', 'apply', '--binary', PATCH_DIR / 'tier3-grant-parameters.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'tier3-access-alignment.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'tier3-send-completion.patch', cwd=tree)
	# Scan every enabled receive band, including analog-only ranges, while keeping the selected VFO mode.
	run('git', 'apply', '--binary', PATCH_DIR / 'scanner-all-rx-bands.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-scan-full-range.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'frequency-scan-morse-ui.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'signal-tools-defaults.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'signal-tools-docs.patch', cwd=tree)
	# Morse listens to received FM audio independently of APRS, with explicit RF-envelope fallback.
	for patch in ('morse-fm-rx-platform.patch', 'morse-audio-dsp.patch',
	              'morse-audio-receive.patch', 'morse-rx-source-ui.patch', 'morse-request-test.patch'):
		run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-station-info.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-voice-start.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'auto-digital.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / ('auto-digital-dstar.patch' if dstar else 'auto-digital-nodstar.patch'), cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'auto-mappings.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'aprs-gps-beacon.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-fm-noise-scale.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dual-am-ysf-dgid.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-grant-diagnostics.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-trunk-scrambler-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'morse-send-key-tone.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'aprs-rx-mute.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'monitor-analog-listen.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'squelch-default-quick-menu.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dtmf-sidetone.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-hotspot-rx-padding.patch', cwd=tree)
	# P25 Phase 1: receive Motorola patch grants through the configured talkgroup filter.
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-motorola-patch-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-defer-keyed-rx-status.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'cps-bulk-dmr-privacy.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'cps-protected-backup.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-ignore-stale-voice-terminator.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-encrypted-voice-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'aprs-fm-dmr-setup.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'encrypted-scan-late-entry.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'adaptive-zone-scan.patch', cwd=tree)
	# DMR: only digital monitor hears every talkgroup; a leftover FM monitor latch no longer does (#289)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-hear-all-fm-monitor-latch.patch', cwd=tree)
	# DMR: an EMB privacy bit no longer mutes a clear call whose LC decoded, and burst F's reverse channel is not
	# privacy (#321)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-emb-pi-call-privacy.patch', cwd=tree)
	# DTMF: no speaker copy of a digit where the sidetone reaches the transmitter and over-deviates it (#311, #326)
	run('git', 'apply', '--binary', PATCH_DIR / 'dtmf-sidetone-off-air.patch', cwd=tree)
	# YSF: DG-ID up and down as side key functions (#307)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-dgid-side-keys.patch', cwd=tree)
	# Dual watch: what the Left/Right (P1/P2) keys do by default and when assigned to the zone functions (#308)
	run('git', 'apply', '--binary', PATCH_DIR / 'dual-watch-zone-key-docs.patch', cwd=tree)
	# Stock codeplug import: DCS words are BCD nibbles, not a decimal number (#338)
	run('git', 'apply', '--binary', PATCH_DIR / 'stock-dcs-bcd.patch', cwd=tree)
	# DMR without an AES engine (DMR + FM preset): refuse AES and Enhanced Privacy channels with the mode reason (#338)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-aes-not-in-build.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-zone-scan-lists.patch', cwd=tree)
	# The scan lists' tab count builds in every host test, with the board macro unset
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-zone-scan-lists-host-build.patch', cwd=tree)
	# DMR: once an LC names a call only its privacy option and a PI header decide; the EMB PI bit is not privacy (#321)
	run('git', 'apply', '--binary', PATCH_DIR / 'dmr-emb-pi-named-call.patch', cwd=tree)
	# VFO: manual AM on every receivable frequency and the 25/8.33 kHz airband step setting (#346, #347)
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-am-rx-and-airband-step.patch', cwd=tree)
	# Zone scan: dwell on the control channel of a P25 trunked channel (#324)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-trunk-zone-scan.patch', cwd=tree)
	# The graphics tests link radio_am.c, which now calls radio_bcast_band
	run('git', 'apply', '--binary', PATCH_DIR / 'vfo-am-rx-gfx-link.patch', cwd=tree)
	# AUTO acquisition and the adaptive empty-stop path shared by VFO and zone scans
	run('git', 'apply', '--binary', PATCH_DIR / 'auto-scan-acquisition.patch', cwd=tree)
	# DM32's hardware-assisted FM frequency and tone capture
	run('git', 'apply', '--binary', PATCH_DIR / 'frequency-copy.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'fd6818-dcs-copy.patch', cwd=tree)
	# Home names the last P25 and NXDN call, a scan says SCAN not DMon (#363); the channel editor offers dPMR (#362)
	run('git', 'apply', '--binary', PATCH_DIR / 'ui-air-last-heard-scan-word-dpmr.patch', cwd=tree)
	# APRS AFSK twist: a board's 1200 Hz tone gain over 2200 Hz; the DM-32 sent 2200 Hz 3.5 dB louder (measured off air)
	run('git', 'apply', '--binary', PATCH_DIR / 'afsk-twist.patch', cwd=tree)
	if dstar:
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-tx-gmsk.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-rfb-interop.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-rfa-2100.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-audio.patch', cwd=tree)
		# Jeff Gustafson's D-STAR TX audio update, jeffgus/DM32-nxdn-p25 b50da3a8.
		run('git', 'apply', '--binary', PATCH_DIR / 'dstar-voice-tone.patch', cwd=tree)
		for header in ('voice_mic.h', 'micagc.h', 'miclimit.h'):
			shutil.copyfile(ROOT / 'src/voice_mic' / header, tree / 'core/dsp' / header)
	run('git', 'apply', '--binary', PATCH_DIR / 'talkaround-key-vfo-home.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'battery-poll.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-trunk-display.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'scan-skip-unknown.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	run('git', 'submodule', 'update', '--init', '--depth=1', 'third_party/FreeRTOS-Kernel', cwd=tree)


def check_monitor_cw():
	"""Run portable RX scan and Morse tests using a native compiler, not C-SKY."""
	root = ROOT / 'experimental/monitor-cw'
	with tempfile.TemporaryDirectory(prefix='dm32-monitor-cw-') as tmp:
		binary = Path(tmp) / 'monitor-cw-test'
		run(*shlex.split(os.environ.get('HOSTCC', 'cc')), '-std=c11',
		    '-Wall', '-Wextra', '-Werror', '-pedantic', '-Os',
		    root / 'test.c', '-o', binary)
		run(binary)
	with tempfile.TemporaryDirectory(prefix='dm32-imet-') as tmp:
		binary = Path(tmp) / 'imet-test'
		run(*shlex.split(os.environ.get('HOSTCC', 'cc')), '-std=c11',
		    '-Wall', '-Wextra', '-Werror', '-pedantic', '-Os',
		    ROOT / 'experimental/sonde/test_imet.c', '-lm', '-o', binary)
		run(binary)
	with tempfile.TemporaryDirectory(prefix='dm-data-rx-') as tmp:
		binary = Path(tmp) / 'data-rx-test'
		run(*shlex.split(os.environ.get('HOSTCC', 'cc')), '-std=c11',
		    '-Wall', '-Wextra', '-Werror', '-pedantic', '-Os',
		    ROOT / 'experimental/data-rx/test_data_rx.c', '-lm', '-o', binary)
		run(binary)


def main():
	ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	ap.add_argument('--tree', type=Path,
	                help='dedicated build directory (must be empty on first use)')
	ap.add_argument('--cross', default=os.environ.get('CROSS', str(ROOT / 'toolchain/bin/csky-elf-')))
	ap.add_argument('--extension', action='append', default=[], choices=(
		'units', 'saver', 'p25-gps', 'p25-alias', 'dstar-gps', 'ysf-gps', 'm17-gps', 'caller-details', 'networks',
		'repeaters'),
		help='opt-in feature for a custom image, repeatable within the same family')
	ap.add_argument('--modem-free', '--signal-tools', action='store_true',
	                help='DM32 Signal Tools without MMDVM hotspot, PPP or DMR IP gateway (keeps serial CPS, voice and satellite)')
	ap.add_argument('--lto', action='store_true', help='enable link-time optimization for the firmware image')
	ap.add_argument('--jobs', type=int, default=min(os.cpu_count() or 2, 8))
	ap.add_argument('--variant', choices=RELEASE_VARIANTS, default='full', help='firmware preset')
	ap.add_argument('--without', action='append', choices=OPTIONAL_MODULES, default=[], metavar='MODULE',
	                help='omit a module (repeatable): ' + ', '.join(OPTIONAL_MODULES))
	ap.add_argument('--with', dest='with_modules', action='append', choices=EXPERIMENTAL_MODULES, default=[],
	                metavar='EXPERIMENTAL_MODULE',
	                help='enable a module (repeatable; Frequency Scan and Morse are already on): ' + ', '.join(EXPERIMENTAL_MODULES))
	ap.add_argument('--lang', action='append', nargs='+', type=language_codes, default=[], metavar='CODE',
	                help='select the UI languages to compile (comma or space separated, repeatable): '
	                + ', '.join(LANGUAGE_CODES) + '. English is always built; without --lang the tree defaults apply')
	ap.add_argument('--default-lang', choices=LANGUAGE_CODES, default=None, metavar='CODE',
	                help='the language the radio starts in (default: en): ' + ', '.join(LANGUAGE_CODES)
	                + '; its catalog is built in even without --lang')
	ap.add_argument('--dstar', action=argparse.BooleanOptionalAction, default=True,
	                help='build experimental D-STAR DV for the VFO and stored channels (RF unverified)')
	ap.add_argument('--voice-agc', action=argparse.BooleanOptionalAction, default=None,
	                help='include the Mic AGC option for M17 and D-STAR (default on DM32 when either mode is built)')
	ap.add_argument('--dstar-tx-gmsk', action='store_true',
	                help='use the experimental Gaussian D-STAR transmitter through the modem FM sample RAM')
	ap.add_argument('--no-m17', action='store_true', help='build with CONFIG_M17=n (M17 voice; Codec 2 real time on the MCU unverified)')
	ap.add_argument('--no-mdc1200', action='store_true', help='build with CONFIG_MDC1200=n (MDC-1200 ID on FM channels)')
	ap.add_argument('--weak-uhf-rx', action=argparse.BooleanOptionalAction, default=True,
	                help='experimental adaptive receive gain on 600-900 MHz (default on)')
	ap.add_argument('--p25-phase2', action='store_true',
	                help='enable experimental P25 Phase 2 trunked voice')
	ap.add_argument('--p25-phase2-calibration', type=Path, metavar='FILE',
	                help='override the measured Phase 2 TX profiles in targets/dm32-p25-phase2-tx.json')
	extended = ap.add_mutually_exclusive_group()
	extended.add_argument('--extended-tx', action='store_true',
	                      help='experimental multimode RX/TX, 200-350 MHz, in a separate build directory')
	extended.add_argument('--extended-fm', action='store_true',
	                help='experimental manual narrow FM, 200-350 MHz, in a separate build directory')
	ap.add_argument('--bench-tx-1p25m', action='store_true',
	                help='write the 220–230 MHz bench build with a separate name and output directory')
	ap.add_argument('--monitor-cw-tests-only', action='store_true',
	                help='run native Monitor Scan/CW regression tests without fetching or building firmware')
	ap.add_argument('--tetra', action='store_true', help='experimental receive-only TETRA, English and Spanish')
	ap.add_argument('--tetrapol', action='store_true', help='experimental receive-only TETRAPOL (ported from C62), French')
	ap.add_argument('--tetra-board', choices=('dm32', 'dm1801pro'), default='dm32',
	                help='select the handheld for --tetra')
	args = ap.parse_args()
	if args.modem_free:
		if (args.tetra or args.tetra_board != 'dm32' or args.p25_phase2 or args.dstar_tx_gmsk or
		    args.extended_fm or args.extended_tx or args.bench_tx_1p25m or args.extension):
			ap.error('--modem-free is a separate DM32 Signal Tools profile')
		if args.variant != 'full' or args.without or not args.dstar or args.no_m17 or args.no_mdc1200:
			ap.error('--modem-free requires the Full voice and application modules')
		if args.tree and args.tree.resolve() in {
		        (ROOT / 'build' / name).resolve() for name in ('tetra', 'tetra-dm1801pro', 'current', 'p25-phase2')}:
			ap.error('--modem-free needs a dedicated build tree')
	if args.tetrapol:
		if args.tetra:
			ap.error('--tetrapol and --tetra are separate profiles')
		if args.tree is None:
			args.tree = ROOT / 'build' / 'tetrapol'
	if args.tetra_board != 'dm32' and not args.tetra:
		ap.error('--tetra-board requires --tetra')
	if args.tetra:
		if (args.variant != 'full' or args.extended_fm or args.extended_tx or args.bench_tx_1p25m or
		    args.p25_phase2 or args.with_modules or args.without or not args.dstar or args.no_m17 or
		    args.no_mdc1200 or args.dstar_tx_gmsk or args.lang or args.default_lang or args.extension):
			ap.error('--tetra is a separate multimode RX profile')
		if args.tree is None:
			args.tree = ROOT / 'build' / ('tetra' if args.tetra_board == 'dm32' else 'tetra-' + args.tetra_board)
	if (args.extended_fm or args.extended_tx) and args.bench_tx_1p25m:
		ap.error('select only one experimental TX profile')
	if args.p25_phase2_calibration and not args.p25_phase2:
		ap.error('--p25-phase2-calibration requires --p25-phase2')
	if args.p25_phase2 and 'p25' in args.without:
		ap.error('--p25-phase2 requires P25')
	if set(args.without) & set(args.with_modules):
		ap.error('the same module cannot be both enabled and disabled')
	check_monitor_cw()
	if args.monitor_cw_tests_only:
		return
	disabled = set(args.without)
	if not args.dstar or args.variant != 'full' or 'p25' in disabled:
		disabled.add('dstar')
	if 'satellite' in args.with_modules and not args.modem_free:
		disabled.update(('dstar', 'm17'))
	if args.no_m17 or args.variant != 'full' or {'p25', 'nxdn', 'ysf'} <= disabled:
		disabled.add('m17')
	if args.no_mdc1200 or 'aprs' in disabled:
		disabled.add('mdc1200')
	dstar = 'dstar' not in disabled
	if args.voice_agc and (args.tetra_board != 'dm32' or (not dstar and 'm17' in disabled)):
		ap.error('--voice-agc needs DM32 with M17 or D-STAR')
	if args.dstar_tx_gmsk and not dstar:
		ap.error('--dstar-tx-gmsk requires the full build with D-STAR enabled')
	build_tree = 'p25-phase2' if args.p25_phase2 else 'current'
	if args.dstar_tx_gmsk:
		build_tree += '-dstar-gmsk'
	if args.modem_free:
		build_tree += '-modem-free'
	tree = (args.tree or ROOT / 'build' / build_tree).resolve()
	# Release presets share the same prepared source tree; CONFIG_DSTAR selects what is compiled.
	# --lang selects the catalogs to compile; English is always built. The start language is English unless
	# --default-lang names another one, whose catalog is then built in too.
	languages = {LANGUAGES[code] for group in args.lang for codes in group for code in codes if code in LANGUAGES}
	default_lang = args.default_lang or 'en'
	if default_lang != 'en':
		languages.add(LANGUAGES[default_lang])
	extra = set(args.extension)
	caller = extra & {'p25-gps', 'p25-alias', 'dstar-gps', 'ysf-gps', 'm17-gps', 'caller-details'}
	directory = extra & {'networks', 'repeaters'}
	if sum((bool(caller), bool(directory), 'units' in extra)) > 1:
		ap.error('caller metadata, networks/repeaters and display units use separate source overlays')
	for feature in sorted(caller):
		if feature.split('-')[0] in disabled:
			ap.error('--extension %s needs its digital mode enabled' % feature)
	prepare(tree, dstar=True, data_rx=args.p25_phase2)
	if args.p25_phase2:
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-rx-acquisition.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-follow-clock.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-sync-fade.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-display-test.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-retry-voice-tap.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-factory-tx.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-build-budget.patch', cwd=tree)
		calibration = args.p25_phase2_calibration
		default_calibration = ROOT / 'targets' / 'dm32-p25-phase2-tx.json'
		if calibration is None and default_calibration.is_file():
			calibration = default_calibration
		if calibration is not None:
			from p25_phase2_profiles import write_profiles
			try:
				write_profiles(tree, 'dm32', calibration)
			except (KeyError, OSError, TypeError, ValueError) as error:
				ap.error(f'P25 Phase 2 TX calibration {calibration}: {error}')
	if args.weak_uhf_rx:
		run('git', 'apply', '--binary', PATCH_DIR / 'weak-uhf-rx.patch', cwd=tree)
	for patch in ('ui-bubble-palettes.patch', 'startup-cat.patch', 'ui-bubble-light-pink.patch'):
		run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'zone-history-reception.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-retry-rx-open.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-passive-type-d.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'broadcast-rds.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'codec2-share-q15-rom.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'reject-erased-modulation.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'rfkv-tag-continuation.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-vw-mic-start.patch', cwd=tree)
	# FM: reject isolated noise spikes on DM32 and hold a new dual-watch reply before the next peek.
	run('git', 'apply', '--binary', PATCH_DIR / 'fm-rx-continuity.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'broadcast-key-dpmr446.patch', cwd=tree)
	run('git', 'apply', '-C1', '--directory=site', ROOT / 'integration/cps/dpmr446.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'night-shift-green.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ui-bubble-channels.patch', cwd=tree)
	# WIRES-X acquisition and reply handling on YSF channels and the VFO
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx-reply.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx-soft-rx.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'update-cat.patch', cwd=tree)
	run('git', 'apply', '-C1', PATCH_DIR / 'p25-adp.patch', cwd=tree)
	if args.p25_phase2:
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-sync-entry.patch', cwd=tree)
	for patch in ('m17-rx-recovery.patch', 'scan-and-fm.patch'):
		run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-simulcast.patch', cwd=tree)
	if args.p25_phase2:
		run('git', 'apply', '--binary', PATCH_DIR / 'p25-phase2-rx-tracking.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dtmf-memory-quick-power.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'radio-feedback-and-alias.patch', cwd=tree)
	if args.weak_uhf_rx:
		run('git', 'apply', '--binary', PATCH_DIR / 'upper-uhf-headroom.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'fd6818-dcs-turnoff.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dm32-airband-unmute.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dcs-qualified-release.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'capacity-plus.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'air-grid-dtmf.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'easy-controls.patch', cwd=tree)
	# The board registry step reads each board's make variables without this build's CONFIG_ values, so an extension
	# whose mode another board lacks (--extension p25-gps) no longer fails a check on that board
	run('git', 'apply', '--binary', PATCH_DIR / 'registry-make-env.patch', cwd=tree)
	# Keep all existing styles and use the supported size optimization on full images.
	for patch in ('factory-centered-scroll.patch', 'factory-centered-scroll-tests.patch'):
		run('git', 'apply', '--binary', '-C1', PATCH_DIR / patch, cwd=tree)
	# GPS: MGRS beside UTM as a Position format, from the same WGS 84 projection
	run('git', 'apply', '--binary', PATCH_DIR / 'gps-mgrs.patch', cwd=tree)
	# Optional overlays are independent of the shipped presets. Keep explicit selections
	# and fail the build on overflow rather than switching off an existing mode.
	if 'saver' in extra:
		for patch in ('battery-saver-ratios.patch', 'battery-saver-long-ratios.patch', 'dm32-saver-listen.patch'):
			run('git', 'apply', '--binary', '-C1', PATCH_DIR / patch, cwd=tree)
	if caller:
		for patch in ('p25-caller-position.patch', 'p25-soft-id.patch', 'p25-soft-id-tx.patch',
		              'dstar-caller-position.patch', 'ysf-caller-position.patch', 'm17-caller-position.patch'):
			run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
		# Tools > Caller details (CONFIG_CALLER_DETAILS): the last station heard in any mode, with what the caller
		# switches chosen read of it
		run('git', 'apply', '--binary', PATCH_DIR / 'caller-details.patch', cwd=tree)
	if directory:
		for patch in ('repeater-networks.patch', 'repeater-list.patch'):
			run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
	if 'units' in extra:
		run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'units-setting.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'radio-issues-dec14.patch', cwd=tree)
	run('git', 'apply', '--binary', '-C1', PATCH_DIR / 'factory-centered-scroll-ci.patch', cwd=tree)
	# P1 / P2 on Home step past the last zone to the VFO, the GPS pages and the APRS stations heard
	run('git', 'apply', '--binary', PATCH_DIR / 'fast-keys-home.patch', cwd=tree)
	# APRS: the beacon symbol and comment set on the radio
	run('git', 'apply', '--binary', PATCH_DIR / 'aprs-symbol-comment.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'my-radio-digital-identity.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'squelch-level-one.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-room-memory.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'p25-trunk-manual-hold.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'wiresx-status-confirmation.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx-directory.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx-reply-diagnostics.patch', cwd=tree)
	# WIRES-X: byte 4 of a reply is the sender's model code; a Yaesu node's '5' means linked (a repeater's node, on air)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx-model-code.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'ysf-wiresx-long-reply.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-scrambler-refresh.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'rename-contact.patch', cwd=tree)
	if not args.p25_phase2:
		run('git', 'apply', '--binary', PATCH_DIR / 'dm32-ysf-budget.patch', cwd=tree)
	# NXDN and dPMR: the receive filter their standards give (root raised cosine and inverse sinc) in the soft modem
	run('git', 'apply', '--binary', PATCH_DIR / 'nxdn-rx-filter.patch', cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'dstar-rfb-bt55.patch', cwd=tree)
	if args.extended_fm or args.extended_tx:
		run('git', 'apply', '--binary', PATCH_DIR / 'extended-fm.patch', cwd=tree)
	if args.extended_tx:
		run('git', 'apply', '--binary', PATCH_DIR / 'extended-tx.patch', cwd=tree)
	if args.p25_phase2:
		run('git', 'apply', '--binary', PATCH_DIR / 'data-rx.patch', cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'pocsag-ric.patch', cwd=tree)
	run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	# Pack the final generated UI assets, without dropping languages or visual styles.
	run('python3', ROOT / 'tools/pack_ui_assets.py', tree, cwd=tree)
	run('git', 'apply', '--binary', PATCH_DIR / 'lossless-ui-decode.patch', cwd=tree)
	if args.modem_free:
		# Keep the shared iMet decoder and the stock monitor, UI and TX path intact in all other builds.
		run('git', 'apply', '--binary', PATCH_DIR / 'signal-tools-imet.patch', cwd=tree)
		run('python3', ROOT / 'tools/integrate_signal_tools.py', tree, cwd=tree)
		run('git', 'apply', '--binary', PATCH_DIR / 'signal-tools-tests.patch', cwd=tree)
	# The version is this repository's commit, the time its commit time: the patched tree is never committed
	if args.tetrapol:
		for patch in ('tetra-rx.patch', 'tetra-connect-group.patch', 'tetra-es.patch', 'tetra-channels.patch'):
			run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
		run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	if args.tetra:
		# tetra-connect-group: a group caller's D-CONNECT / D-TX-GRANTED no longer turns the group call into a private one
		patches = ['tetra-rx.patch', 'tetra-connect-group.patch', 'tetra-es.patch', 'tetra-channels.patch']
		if args.tetra_board == 'dm1801pro':
			patches.append('tetra-dm1801pro.patch')
		for patch in patches:
			run('git', 'apply', '--binary', PATCH_DIR / patch, cwd=tree)
		run('python3', tree / 'tools/i18n.py', '--sync', cwd=tree)
	# Apply after the optional mode overlays. Default follows M17/D-STAR in config/features.mk
	# so direct make, release manifests and the mode presets all see the same audio path.
	if args.tetra_board == 'dm32':
		run('git', 'apply', '--binary', PATCH_DIR / 'voice-mic-agc.patch', cwd=tree)
	version = out('git', 'rev-parse', '--short=8', 'HEAD', cwd=ROOT)
	git_time = out('git', 'log', '-1', '--format=%ct', 'HEAD', cwd=ROOT)
	p25_phase2_options = ()
	if args.p25_phase2:
		version += '-p25p2'
		p25_phase2_options = ('CONFIG_P25=y', 'CONFIG_P25_TRUNK=y', 'CONFIG_DMR_REPLAY=n', 'CONFIG_AIR_RAW=n')
	if args.dstar_tx_gmsk:
		# The CPS firmware-version field carries at most 15 characters.
		version = version[:7] + '-p2gmsk' if args.p25_phase2 else version + '-gmsk'
	# Reserve more main RAM for the private D-STAR build while keeping the host link and APRS enabled.
	dstar_options = ('CONFIG_NET_HTTP=n', 'CONFIG_SFR=n') if dstar or 'satellite' in args.with_modules or args.p25_phase2 else ()
	variant = ('VARIANT=' + args.variant,) if args.variant != 'full' else ()
	bench_options = ()
	if args.bench_tx_1p25m:
		variant_suffix = '' if args.variant == 'full' else '-' + args.variant
		bench_options = (f'BUILD=build/dm32{variant_suffix}-bench-1p25m',)
		version += '-bench-1p25m'
	extended_options = ()
	if args.extended_fm or args.extended_tx:
		variant_suffix = '' if args.variant == 'full' else '-' + args.variant
		profile = 'tx' if args.extended_tx else 'fm'
		extended_options = (f'BUILD=build/dm32{variant_suffix}-ext-{profile}',)
		version = version[:11] + '-x' + profile
	custom = (args.without or args.with_modules or not args.dstar or args.no_m17 or args.no_mdc1200 or bench_options
	          or args.p25_phase2 or args.dstar_tx_gmsk or args.lang or args.default_lang or args.lto or extra)
	preset = 'custom' if custom or args.modem_free else args.variant
	options = {name: 'n' for key, name in OPTIONAL_MODULES.items() if key in disabled}
	options['M17'] = 'n' if 'm17' in disabled else 'y'
	options['MDC1200'] = 'n' if 'mdc1200' in disabled else 'y'
	options['DSTAR'] = 'y' if dstar else 'n'
	if args.voice_agc is not None and args.tetra_board == 'dm32':
		options['VOICE_MIC_AGC'] = 'y' if args.voice_agc else 'n'
	# --lang is a selection: the languages it does not name are left out, so several catalogs share the flash.
	# Without it, the tree's own defaults apply; --default-lang only adds its catalog and the start switch.
	if args.lang:
		options.update({f'LANG_{code}': 'y' if code in languages else 'n' for code in LANGUAGES.values()})
	elif languages:
		options.update({f'LANG_{code}': 'y' for code in sorted(languages)})
	if args.default_lang:
		options.update({f'LANG_DEFAULT_{code}': 'y' if code == LANGUAGES.get(default_lang) else 'n'
		                for code in LANGUAGES.values()})
	if args.dstar_tx_gmsk:
		options['DSTAR_TX_GMSK'] = 'y'
	options.update({name: 'y' if key in args.with_modules or (key in SIGNAL_MODULES and key not in disabled)
	                else 'n' for key, name in EXPERIMENTAL_MODULES.items()})
	# The published Full image has a satellite store. Keep the dedicated
	# --with satellite preset and custom/Phase 2 configurations independent.
	if preset == 'full' or args.modem_free:
		options['SATELLITE_TLE'] = 'y'
	if args.modem_free:
		version += '-sig'
		# Leave room for FFT/SSTV buffers and the voice stacks. Serial CPS stays on.
		options.update(HOTSPOT='n', HOTSPOT_SPLIT='n', HOTSPOT_M17='n', NET_PPP='n', DMR_IP_GATEWAY='n')
	for feature in sorted(caller):
		options[feature.upper().replace('-', '_')] = 'y'
	if 'units' in extra:
		options['UNITS'] = 'y'
	if 'networks' in extra:
		options['DMR_NETWORKS'] = 'y'
	if 'repeaters' in extra:
		options['REPEATER_LIST'] = 'y'
	lto_options = ('LTO=1',) if args.lto or args.variant == 'full' else ()
	if args.tetrapol:
		tp_dst = tree / 'core' / 'tetrapol'
		tp_dst.mkdir(parents=True, exist_ok=True)
		for f in (ROOT / 'src' / 'tetrapol').glob('*'):
			if f.is_file():
				shutil.copy2(f, tp_dst / f.name)
		mk = tree / 'Makefile'
		mk_txt = mk.read_text(encoding='utf-8')
		if 'CORE_DIRS += core/tetrapol' not in mk_txt:
			mk_txt = mk_txt.replace(
				'CORE_DIRS += core/tetra\n',
				'CORE_DIRS += core/tetra\nCORE_DIRS += core/tetrapol\n',
				1,
			)
			mk_txt = mk_txt.replace(
				'CPPFLAGS += -Ihal',
				'CPPFLAGS += -DCONFIG_TETRAPOL=1 -Ihal',
				1,
			)
			mk.write_text(mk_txt, encoding='utf-8')
		version += '-tetrapol'
		preset = 'custom'
		options.update(TETRA='y', TETRAPOL='y', NET_PPP='n', DMR_IP_GATEWAY='n', SATELLITE_TLE='n',
		               LANG_FR='y', LANG_DEFAULT_FR='y')
	if args.tetra:
		# Leave the codec region untouched and keep every voice mode in this profile.
		version += '-tetra'
		preset = 'custom'
		options.update(TETRA='y', NET_PPP='n', DMR_IP_GATEWAY='n', SATELLITE_TLE='n',
		               LANG_ES='y', LANG_DEFAULT_ES='y')
		if args.tetra_board == 'dm1801pro':
			options.update(UI_KAWAII='n', MONITOR_SCAN='n', CW='n')
	make_args = ('BOARD=' + args.tetra_board, 'CROSS=' + args.cross, 'GITVERSION=' + version, 'GITDIRTY=',
	             'RFOUNDRY_GIT_TIME=' + git_time, 'RFOUNDRY_PRESET=' + preset,
	             *variant, *bench_options, *extended_options, *lto_options,
	             *(f'CONFIG_{name}={value}' for name, value in options.items()), *dstar_options, *p25_phase2_options)
	run('make', '-j%d' % args.jobs, *make_args, 'all', 'stack-check', cwd=tree)
	if args.modem_free:
		config = out('make', '-s', *make_args, 'print-config', cwd=tree)
		(tree / 'signal-tools-build-config.txt').write_text(config + '\n')


if __name__ == '__main__':
	main()
