#!/usr/bin/env python3
"""
Test suite for StoveLink service components.
Tests ThermalImageGenerator image flip and encoding, and the device log sidecar.
"""

import sys
import numpy as np
import base64
from io import BytesIO
from pathlib import Path

# Add the service directory this file lives in to the path
sys.path.insert(0, str(Path(__file__).resolve().parent))

from stovelink_service import (
    CameraImageGenerator,
    StoveLinkCamDecoder,
    StoveLinkDecoder,
    StoveLinkService,
    ThermalImageGenerator,
)
import json
import struct
import h5py
import tempfile
from types import SimpleNamespace
from unittest import mock


class TestThermalImageGenerator:
    """Test cases for ThermalImageGenerator"""

    def __init__(self):
        self.generator = ThermalImageGenerator(width=32, height=24)
        self.test_count = 0
        self.passed_count = 0

    def test_frame_to_rgb_shape(self):
        """Test that frame_to_rgb produces correct shape RGB output"""
        print("\n=== Test 1: Frame to RGB Shape ===")
        self.test_count += 1

        # Create a test frame (24x32)
        frame = np.ones((24, 32), dtype=np.float32) * 25.0

        rgb_data = self.generator.frame_to_rgb(frame)

        print(f"Input frame shape: {frame.shape}")
        print(f"Output RGB shape: {rgb_data.shape}")
        print(f"Expected shape: (24, 32, 3)")

        assert rgb_data.shape == (24, 32, 3), f"Shape mismatch: {rgb_data.shape} != (24, 32, 3)"
        assert rgb_data.dtype == np.uint8, f"Dtype should be uint8, got {rgb_data.dtype}"

        print("✓ Frame to RGB shape test passed")
        self.passed_count += 1

    def test_horizontal_flip(self):
        """Test that frame_to_rgb flips the image left-right"""
        print("\n=== Test 2: Horizontal Flip ===")
        self.test_count += 1

        # Create a frame with distinctive left-right pattern
        # Left side: cold (20°C), Right side: hot (80°C)
        frame = np.ones((24, 32), dtype=np.float32)
        frame[:, :16] = 20.0  # Left half: cold
        frame[:, 16:] = 80.0  # Right half: hot

        rgb_data = self.generator.frame_to_rgb(frame)

        # After flipping:
        # - Left side should be hot (was right)
        # - Right side should be cold (was left)

        # In RGB data, hot pixels will have high R value, cold will have high B value
        left_pixels = rgb_data[:, :8, :]  # Leftmost 8 columns
        right_pixels = rgb_data[:, -8:, :]  # Rightmost 8 columns

        left_avg_r = np.mean(left_pixels[:, :, 0])
        right_avg_r = np.mean(right_pixels[:, :, 0])

        left_avg_b = np.mean(left_pixels[:, :, 2])
        right_avg_b = np.mean(right_pixels[:, :, 2])

        print(f"Original: Left=20°C (cold), Right=80°C (hot)")
        print(f"After flip:")
        print(f"  Left pixels: avg R={left_avg_r:.1f}, avg B={left_avg_b:.1f}")
        print(f"  Right pixels: avg R={right_avg_r:.1f}, avg B={right_avg_b:.1f}")
        print(f"Expected: Left should be hot (high R), Right should be cold (high B)")

        # After flip, left should be hotter than right
        # This is verified by R channel being higher on left than right
        assert left_avg_r > right_avg_r, (
            f"Left side R should be higher than right (flip not working): {left_avg_r} vs {right_avg_r}"
        )
        assert left_avg_b < right_avg_b, (
            f"Left side B should be lower than right (flip not working): {left_avg_b} vs {right_avg_b}"
        )

        print("✓ Horizontal flip test passed")
        self.passed_count += 1

    def test_grayscale_colormap(self):
        """Test grayscale colormap output"""
        print("\n=== Test 3: Grayscale Colormap ===")
        self.test_count += 1

        frame = np.array([[10.0, 30.0], [50.0, 70.0]], dtype=np.float32)

        rgb_data = self.generator.frame_to_rgb(frame, colormap="grayscale")

        # In grayscale, R=G=B for each pixel
        print(f"Grayscale output shape: {rgb_data.shape}")

        for i in range(rgb_data.shape[0]):
            for j in range(rgb_data.shape[1]):
                r, g, b = rgb_data[i, j, :]
                assert r == g == b, f"Grayscale mismatch at ({i},{j}): R={r}, G={g}, B={b}"

        print("✓ Grayscale colormap test passed")
        self.passed_count += 1

    def test_ironbow_colormap(self):
        """Test ironbow colormap produces distinct colors"""
        print("\n=== Test 4: Ironbow Colormap ===")
        self.test_count += 1

        # Create frame with temperature gradient (proper 24x32 size)
        frame = np.zeros((24, 32), dtype=np.float32)
        frame[:12, :] = 10.0  # Top half: cold
        frame[12:, :] = 110.0  # Bottom half: hot

        rgb_data = self.generator.frame_to_rgb(frame, colormap="ironbow")

        print(f"Temperature gradient: {frame.min():.1f}°C to {frame.max():.1f}°C")
        print(f"RGB output shape: {rgb_data.shape}")

        # Verify that different temperatures produce different colors
        cold_pixels = rgb_data[:6, :, :]  # Top section: cold
        hot_pixels = rgb_data[-6:, :, :]  # Bottom section: hot

        cold_pixel = np.mean(cold_pixels, axis=(0, 1)).astype(int)
        hot_pixel = np.mean(hot_pixels, axis=(0, 1)).astype(int)

        print(f"Cold pixel avg (10°C): R={cold_pixel[0]}, G={cold_pixel[1]}, B={cold_pixel[2]}")
        print(f"Hot pixel avg (110°C): R={hot_pixel[0]}, G={hot_pixel[1]}, B={hot_pixel[2]}")

        # Cold should have more blue, hot should have more red
        assert cold_pixel[2] > cold_pixel[0], "Cold pixels should be blue"
        assert hot_pixel[0] > hot_pixel[2], "Hot pixels should be red"

        print("✓ Ironbow colormap test passed")
        self.passed_count += 1

    def test_encode_bmp(self):
        """Test BMP encoding produces valid BMP data"""
        print("\n=== Test 5: BMP Encoding ===")
        self.test_count += 1

        # Create simple RGB data
        rgb_data = np.zeros((24, 32, 3), dtype=np.uint8)
        rgb_data[:, :, 0] = 255  # Red channel

        bmp_data = self.generator.encode_bmp(rgb_data)

        print(f"BMP data size: {len(bmp_data)} bytes")
        print(f"First 2 bytes: {bmp_data[:2]}")

        # Check BMP signature
        assert bmp_data[:2] == b"BM", f"BMP signature invalid: {bmp_data[:2]}"

        # Parse file size from header (bytes 2-6, little-endian)
        file_size = struct.unpack("<I", bmp_data[2:6])[0]
        print(f"File size from header: {file_size}")
        assert len(bmp_data) == file_size, f"File size mismatch: {len(bmp_data)} != {file_size}"

        # Parse pixel data offset (bytes 10-14, little-endian)
        pixel_offset = struct.unpack("<I", bmp_data[10:14])[0]
        print(f"Pixel data offset: {pixel_offset}")
        assert pixel_offset == 54, f"Pixel offset should be 54, got {pixel_offset}"

        print("✓ BMP encoding test passed")
        self.passed_count += 1

    def test_base64_encoding(self):
        """Test get_base64_image returns valid base64"""
        print("\n=== Test 6: Base64 Encoding ===")
        self.test_count += 1

        frame = np.ones((24, 32), dtype=np.float32) * 25.0
        base64_image = self.generator.get_base64_image(frame)

        print(f"Base64 string length: {len(base64_image)}")

        # Verify it's valid base64
        try:
            decoded = base64.b64decode(base64_image)
            print(f"Decoded BMP size: {len(decoded)} bytes")
            assert decoded[:2] == b"BM", "Decoded data should be BMP"
            print("✓ Base64 encoding test passed")
            self.passed_count += 1
        except Exception as e:
            print(f"✗ Base64 decoding failed: {e}")
            raise

    def test_fixed_temperature_range(self):
        """Test fixed min/max temperature range"""
        print("\n=== Test 7: Fixed Temperature Range ===")
        self.test_count += 1

        # Create generator with fixed range 0-100°C
        fixed_generator = ThermalImageGenerator(width=32, height=24, min_temp=0.0, max_temp=100.0)

        # Create frame with temperatures outside the fixed range
        frame = np.ones((24, 32), dtype=np.float32) * 200.0  # All pixels 200°C

        # Generate RGB with fixed range
        rgb_fixed = fixed_generator.frame_to_rgb(frame)

        # Generate RGB with dynamic range (should be all white since all same temp)
        rgb_dynamic = self.generator.frame_to_rgb(frame)

        print(f"Frame temperature: {frame[0, 0]:.1f}°C")
        print(f"Fixed range: 0-100°C")
        print(f"Dynamic range: {frame.min():.1f}-{frame.max():.1f}°C")

        # With fixed range 0-100, 200°C should map to max (1.0 normalized)
        # In ironbow, max temp is red
        avg_r_fixed = np.mean(rgb_fixed[:, :, 0])
        avg_g_fixed = np.mean(rgb_fixed[:, :, 1])
        avg_b_fixed = np.mean(rgb_fixed[:, :, 2])

        print(f"Fixed range RGB avg: R={avg_r_fixed:.1f}, G={avg_g_fixed:.1f}, B={avg_b_fixed:.1f}")

        # Should be red (high R, low G/B)
        assert avg_r_fixed > 200, "Fixed range should produce red colors for high temp"
        assert avg_g_fixed < 100, "Fixed range should have low green"
        assert avg_b_fixed < 100, "Fixed range should have low blue"

        print("✓ Fixed temperature range test passed")
        self.passed_count += 1

    def test_stovelink_decoder_integration(self):
        """Test integration with StoveLinkDecoder"""
        print("\n=== Test 8: StoveLink Decoder Integration ===")
        self.test_count += 1

        decoder = StoveLinkDecoder()

        # Create a test packet
        header = struct.pack(
            "<IIfHfH",
            0,  # sequence_id
            1000,  # timestamp_ms
            50.0,  # vent_pct
            300,  # combustion_time
            20.0,  # tmp36_temp
            0,
        )  # reserved

        # Create thermal data with left-right gradient
        thermal_data = []
        for i in range(768):
            # Create pattern: left side cooler, right side hotter
            pixel_idx = i % 32  # Column index (0-31)
            temp = 20.0 + (pixel_idx / 32.0) * 60.0  # 20-80°C gradient
            thermal_data.append(int(temp * 10))  # Convert to 0.1°C units

        body = struct.pack("<768H", *thermal_data)
        packet = header + body

        # Decode packet
        decoded = decoder.decode_packet(packet)
        thermal_frame = decoded["thermal_frame"]

        print(f"Decoded thermal frame shape: {thermal_frame.shape}")
        print(f"Frame min temp: {thermal_frame.min():.1f}°C, max temp: {thermal_frame.max():.1f}°C")

        # Generate RGB image (should be flipped)
        rgb_data = self.generator.frame_to_rgb(thermal_frame)

        print(f"Generated RGB shape: {rgb_data.shape}")

        # After flip, left should be hot, right should be cool
        left_pixels = rgb_data[:, :8, :]
        right_pixels = rgb_data[:, -8:, :]

        left_avg_r = np.mean(left_pixels[:, :, 0])
        right_avg_r = np.mean(right_pixels[:, :, 0])

        print(f"After flip - Left R avg: {left_avg_r:.1f}, Right R avg: {right_avg_r:.1f}")
        assert left_avg_r > right_avg_r, "Flip should reverse temperature gradient"

        print("✓ StoveLink decoder integration test passed")
        self.passed_count += 1

    def run_all_tests(self):
        """Run all test cases"""
        print("=" * 60)
        print("ThermalImageGenerator Test Suite")
        print("=" * 60)

        try:
            self.test_frame_to_rgb_shape()
            self.test_horizontal_flip()
            self.test_grayscale_colormap()
            self.test_ironbow_colormap()
            self.test_encode_bmp()
            self.test_base64_encoding()
            self.test_fixed_temperature_range()
            self.test_stovelink_decoder_integration()

            print("\n" + "=" * 60)
            print(f"✓ All tests passed! ({self.passed_count}/{self.test_count})")
            print("=" * 60)
            return True
        except AssertionError as e:
            print(f"\n✗ Test failed: {e}")
            print(f"Tests passed: {self.passed_count}/{self.test_count}")
            return False
        except Exception as e:
            print(f"\n✗ Unexpected error: {e}")
            import traceback

            traceback.print_exc()
            return False


def make_packet(sequence_id, combustion_time, max_temp=100.0, vent_pct=50.0):
    "StoveLink packet with a flat thermal frame at max_temp °C"
    header = struct.pack(
        "<IIfHfH", sequence_id, sequence_id * 10000, vent_pct, combustion_time, 20.0, 0
    )
    return header + struct.pack("<768H", *([int(max_temp * 10)] * 768))


def make_camera_packet(
    sequence_id=1,
    timestamp_ms=10000,
    burst_duration_ms=1200,
    aec_value=512,
    agc_gain_raw=0x10,
    agc_gain_x100=200,
    burst_frames=12,
    xclk_mhz_x10=100,
    roi=(16, 12, 128, 96),
    src_size=(160, 120),
    out_size=(32, 24),
    flags=0x1F,
    rgb_bands=(10, 20, 180, 220, 200, 15, 190, 40, 10),
    sensor_yavg=88,
    mean_frame=None,
    std_frame=None,
    magic=b"SLCM",
    version=1,
):
    """Build a StoveLink optical/NIR camera sidecar binary packet (SLCM v1)."""
    if mean_frame is None:
        mean_frame = np.full((24, 32), 64.25, dtype=np.float32)
    if std_frame is None:
        std_frame = np.full((24, 32), 12.50, dtype=np.float32)

    header = struct.pack(
        StoveLinkCamDecoder.HEADER_FORMAT,
        magic,
        version,
        flags,
        StoveLinkCamDecoder.HEADER_SIZE,
        sequence_id,
        timestamp_ms,
        burst_duration_ms,
        aec_value,
        agc_gain_raw,
        burst_frames,
        xclk_mhz_x10,
        roi[0],
        roi[1],
        roi[2],
        roi[3],
        src_size[0],
        src_size[1],
        out_size[0],
        out_size[1],
        agc_gain_x100,
        *rgb_bands,
        sensor_yavg,
        0,
    )
    mean_u16 = np.clip(np.round(mean_frame * 100.0), 0, 25500).astype("<u2").tobytes()
    std_u16 = np.clip(np.round(std_frame * 100.0), 0, 25500).astype("<u2").tobytes()
    return header + mean_u16 + std_u16


class TestDeviceLog:
    """Test cases for the device log sidecar written next to each HDF5 file"""

    def __init__(self):
        self.test_count = 0
        self.passed_count = 0
        self.client = SimpleNamespace(publish=lambda *args, **kwargs: None)

    def make_service(self, hdf5_dir, **kwargs):
        service = StoveLinkService(
            mqtt_host="localhost",
            mqtt_port=1883,
            input_topic="burnie/stovelink",
            dynamic_topic="burnie/thermal_camera/dynamic",
            static_topic="burnie/thermal_camera/static",
            static_min_temp=100.0,
            static_max_temp=350.0,
            hdf5_dir=hdf5_dir,
            log_topic="burnie/log",
            **kwargs,
        )
        service.storage.open()
        return service

    def send(self, service, topic, payload):
        message = SimpleNamespace(topic=topic, payload=payload)
        service._on_message(self.client, None, message)

    def send_log(self, service, text):
        self.send(service, "burnie/log", text.encode())

    def send_packet(self, service, sequence_id, combustion_time):
        self.send(service, "burnie/stovelink", make_packet(sequence_id, combustion_time))

    def read_log(self, path):
        return [line.split("\t") for line in Path(path).read_text().splitlines()]

    def test_lines_stamped_with_next_packet(self):
        """Log lines are held until the next packet and stamped with its sequence and time"""
        print("\n=== Device log 1: Lines Stamped With Next Packet ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            self.send_packet(service, 1, 100)
            self.send_log(service, "INFO vent_closer: Closing to position 0.500")
            self.send_log(service, "DEBUG stovelink: StoveLink packet: seq=2, ts=1, vent=50.0%")
            log_path = Path(tmp) / "current_cycle.log"
            assert not log_path.exists(), "Lines should be held until the next packet"
            self.send_packet(service, 2, 110)
            service.storage.close()

            rows = self.read_log(log_path)
            print(f"Log rows: {rows}")
            assert len(rows) == 1, "The StoveLink packet echo should be excluded"
            received, seq, comb, text = rows[0]
            assert (seq, comb) == ("2", "110"), f"Expected next packet 2/110, got {seq}/{comb}"
            assert text == "INFO vent_closer: Closing to position 0.500"
            assert "T" in received, "Received time should be an ISO timestamp"
        print("✓ Lines stamped with next packet test passed")
        self.passed_count += 1

    def test_rotation_moves_log_with_hdf5(self):
        """On a combustion time reset, the log is archived with the HDF5 file and the lines that
        preceded the reset packet go to the new cycle"""
        print("\n=== Device log 2: Rotation Moves Log With HDF5 ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            self.send_packet(service, 1, 3000)
            self.send_log(service, "INFO temperature_target: temp_control regulate -> coals")
            self.send_packet(service, 2, 3010)
            self.send_log(service, "INFO temperature_target: temp_control start: reload")
            self.send_packet(service, 3, 0)  # combustion time reset: new cycle
            service.storage.close()

            archived = list(Path(tmp).glob("*/*/*.h5"))
            assert len(archived) == 1, f"Expected one archived HDF5 file, got {archived}"
            old_log = archived[0].with_suffix(".log")
            assert old_log.exists(), f"Log should be archived next to {archived[0].name}"
            old_rows = self.read_log(old_log)
            new_rows = self.read_log(Path(tmp) / "current_cycle.log")
            print(f"Archived log: {old_rows}")
            print(f"New cycle log: {new_rows}")
            assert [r[3] for r in old_rows] == [
                "INFO temperature_target: temp_control regulate -> coals"
            ]
            assert [r[3] for r in new_rows] == [
                "INFO temperature_target: temp_control start: reload"
            ]
            assert (new_rows[0][1], new_rows[0][2]) == ("3", "0")
        print("✓ Rotation moves log with HDF5 test passed")
        self.passed_count += 1

    def test_flush_without_packets(self):
        """Lines are written with '-' stamps when no packet follows within the hold time"""
        print("\n=== Device log 3: Flush Without Packets ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp, log_hold_seconds=30.0)
            with mock.patch("stovelink_service.time.monotonic", side_effect=[0.0, 0.0, 31.0, 31.0]):
                self.send_log(service, "WARNING __main__: Slow operation")
                self.send_log(service, "Traceback (most recent call last):\n  File x")
            service.storage.close()

            text = (Path(tmp) / "current_cycle.log").read_text()
            print(f"Log text: {text!r}")
            lines = text.splitlines()
            assert lines[0].split("\t")[1:] == ["-", "-", "WARNING __main__: Slow operation"]
            assert lines[2] == "\t\t\t  File x", "Continuation lines should be indented"
        print("✓ Flush without packets test passed")
        self.passed_count += 1

    def test_packets_still_processed(self):
        """Packets on the input topic are still decoded and stored with a log topic set"""
        print("\n=== Device log 4: Packets Still Processed ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            self.send_packet(service, 7, 50)
            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                frames = h5["mlx90640_frames"].shape[0]
            service.storage.close()
            assert service.packet_count == 1 and frames == 1, "Packet should be stored"
        print("✓ Packets still processed test passed")
        self.passed_count += 1

    def test_readable_during_cycle(self):
        """The current cycle's files can be read between packets, and stay writable after"""
        print("\n=== Device log 5: Readable During Cycle ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            self.send_packet(service, 1, 10)
            self.send_log(service, "INFO vent_closer: Closed")
            self.send_packet(service, 2, 20)
            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                seq = list(h5["sequence_ids"][:])
            log_text = (Path(tmp) / "current_cycle.log").read_text()
            self.send_packet(service, 3, 30)
            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                seq_after = list(h5["sequence_ids"][:])
            service.storage.close()
            print(f"Read during the cycle: seq {seq}, then {seq_after}")
            assert seq == [1, 2] and seq_after == [1, 2, 3]
            assert "INFO vent_closer: Closed" in log_text
        print("✓ Readable during cycle test passed")
        self.passed_count += 1

    def test_failed_write_retried(self):
        """A packet that can't be written (file busy) is kept and written with the next one"""
        print("\n=== Device log 6: Failed Write Retried ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            real_file = h5py.File
            calls = {"n": 0}

            def busy_once(*args, **kwargs):
                calls["n"] += 1
                if calls["n"] == 1:
                    raise PermissionError(13, "Permission denied")
                return real_file(*args, **kwargs)

            with mock.patch("stovelink_service.h5py.File", side_effect=busy_once):
                self.send_packet(service, 1, 10)
                assert len(service.storage.pending) == 1, "Unwritten packet should be kept"
                self.send_packet(service, 2, 20)
            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                seq = list(h5["sequence_ids"][:])
            service.storage.close()
            print(f"Stored after the retry: seq {seq}")
            assert seq == [1, 2] and not service.storage.pending
        print("✓ Failed write retried test passed")
        self.passed_count += 1

    def run_all_tests(self):
        print("=" * 60)
        print("Device Log Sidecar Test Suite")
        print("=" * 60)
        try:
            self.test_lines_stamped_with_next_packet()
            self.test_rotation_moves_log_with_hdf5()
            self.test_flush_without_packets()
            self.test_packets_still_processed()
            self.test_readable_during_cycle()
            self.test_failed_write_retried()
            print("\n" + "=" * 60)
            print(f"✓ All tests passed! ({self.passed_count}/{self.test_count})")
            print("=" * 60)
            return True
        except AssertionError as e:
            print(f"\n✗ Test failed: {e}")
            print(f"Tests passed: {self.passed_count}/{self.test_count}")
            return False
        except Exception as e:
            print(f"\n✗ Unexpected error: {e}")
            import traceback

            traceback.print_exc()
            return False


class TestBurnCycle:
    """Test cases for ending a cycle when the burn is over and resuming on the next firing"""

    # Cycle end limits, mirroring HDF5Storage
    MAX_BURN_SECONDS = 6 * 3600
    TEMP_CHECK_AFTER_SECONDS = 2 * 3600

    def __init__(self):
        self.test_count = 0
        self.passed_count = 0
        self.client = SimpleNamespace(publish=lambda *args, **kwargs: None)

    def make_service(self, hdf5_dir, **kwargs):
        service = StoveLinkService(
            mqtt_host="localhost",
            mqtt_port=1883,
            input_topic="burnie/stovelink",
            dynamic_topic="burnie/thermal_camera/dynamic",
            static_topic="burnie/thermal_camera/static",
            static_min_temp=100.0,
            static_max_temp=350.0,
            hdf5_dir=hdf5_dir,
            **kwargs,
        )
        service.storage.open()
        return service

    def send(self, service, topic, payload):
        message = SimpleNamespace(topic=topic, payload=payload)
        service._on_message(self.client, None, message)

    def send_packet(self, service, sequence_id, combustion_time, max_temp=100.0):
        self.send(
            service, "burnie/stovelink", make_packet(sequence_id, combustion_time, max_temp)
        )

    def stored_sequences(self, path):
        with h5py.File(path, "r") as h5:
            return list(h5["sequence_ids"][:])

    def test_max_burn_duration_ends_cycle(self):
        """A burn past the 6 h limit ends the cycle even with fire still in the frame"""
        print("\n=== Burn cycle 1: Max Burn Duration Ends Cycle ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            self.send_packet(service, 1, self.MAX_BURN_SECONDS - 20)
            assert service.storage.is_open, "Cycle should still be open before the limit"
            self.send_packet(service, 2, self.MAX_BURN_SECONDS + 10)
            assert not service.storage.is_open, "Cycle should be ended past the limit"
            assert not (Path(tmp) / "current_cycle.h5").exists(), "Current file should be archived"
            archived = list(Path(tmp).glob("*/*/*.h5"))
            assert len(archived) == 1, f"Expected one archived HDF5 file, got {archived}"
            assert self.stored_sequences(archived[0]) == [1, 2], (
                "The frame that ended the cycle should be stored with the burn"
            )
        print("✓ Max burn duration ends cycle test passed")
        self.passed_count += 1

    def test_cold_frame_after_two_hours_ends_cycle(self):
        """A burn that shows no fire after 2 h is down to coals: the cycle ends"""
        print("\n=== Burn cycle 2: Cold Frame After Two Hours Ends Cycle ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp)
            self.send_packet(service, 1, self.TEMP_CHECK_AFTER_SECONDS - 10, max_temp=80.0)
            assert service.storage.is_open, "Cold frames before 2 h should not end the cycle"
            self.send_packet(service, 2, self.TEMP_CHECK_AFTER_SECONDS + 10, max_temp=150.0)
            assert service.storage.is_open, "Fire in the frame should keep the cycle open"
            self.send_packet(service, 3, self.TEMP_CHECK_AFTER_SECONDS + 30, max_temp=40.0)
            assert not service.storage.is_open, "A cold frame after 2 h should end the cycle"
            archived = list(Path(tmp).glob("*/*/*.h5"))
            assert self.stored_sequences(archived[0]) == [1, 2, 3]
        print("✓ Cold frame after two hours ends cycle test passed")
        self.passed_count += 1

    def test_nothing_written_until_next_cycle(self):
        """After the cycle ends, packets and log lines are not written; the next combustion
        time reset resumes writing with a fresh file"""
        print("\n=== Burn cycle 3: Nothing Written Until Next Cycle ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp, log_topic="burnie/log")
            self.send_packet(service, 1, self.TEMP_CHECK_AFTER_SECONDS + 10, max_temp=30.0)
            assert not service.storage.is_open, "Cold burn should have ended the cycle"
            archived = list(Path(tmp).glob("*/*/*.h5"))
            archived_sequences = self.stored_sequences(archived[0])

            # The stove sits cold: frames keep arriving but nothing is written
            self.send_packet(service, 2, self.TEMP_CHECK_AFTER_SECONDS + 30, max_temp=30.0)
            service._on_log_message(b"INFO temperature_target: temp_control start: reload")
            self.send_packet(service, 3, self.TEMP_CHECK_AFTER_SECONDS + 60, max_temp=30.0)
            assert service.packet_count == 3, "Packets should still be processed"
            assert not (Path(tmp) / "current_cycle.h5").exists(), "Nothing should be written"
            assert not (Path(tmp) / "current_cycle.log").exists(), "No log sidecar while idle"
            assert self.stored_sequences(archived[0]) == archived_sequences, (
                "The archived cycle should not change after the end"
            )

            # Days later the vent is opened for a reload: combustion time resets
            self.send_packet(service, 4, 0, max_temp=30.0)
            assert service.storage.is_open, "A combustion time reset should resume writing"
            assert self.stored_sequences(Path(tmp) / "current_cycle.h5") == [4], (
                "The new cycle should start with the reset packet"
            )
            assert len(list(Path(tmp).glob("*/*/*.h5"))) == 1, "No extra archive from resuming"
        print("✓ Nothing written until next cycle test passed")
        self.passed_count += 1

    def test_log_dropped_between_cycles(self):
        """Device log lines flushed between cycles are dropped, while the line logged just
        before the reset packet is filed with the new cycle"""
        print("\n=== Burn cycle 4: Log Dropped Between Cycles ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp, log_topic="burnie/log")
            self.send_packet(service, 1, self.TEMP_CHECK_AFTER_SECONDS + 10, max_temp=30.0)
            assert not service.storage.is_open, "Cold burn should have ended the cycle"
            # An idle line flushed by the next idle packet: dropped, nothing is written
            service._on_log_message(b"WARNING __main__: Coals detected, waiting")
            self.send_packet(service, 2, self.TEMP_CHECK_AFTER_SECONDS + 40, max_temp=30.0)
            assert not (Path(tmp) / "current_cycle.log").exists(), "Idle lines are not written"
            # The reload line logged just before the reset packet belongs to the new cycle
            service._on_log_message(b"INFO temperature_target: temp_control start: reload")
            self.send_packet(service, 3, 0)  # combustion time reset: new cycle
            self.send_packet(service, 4, 10)
            service.storage.close()

            new_rows = self.read_log(Path(tmp) / "current_cycle.log")
            print(f"New cycle log: {new_rows}")
            assert [r[3] for r in new_rows] == [
                "INFO temperature_target: temp_control start: reload"
            ], "The reload line should be filed with the new cycle"
            assert (new_rows[0][1], new_rows[0][2]) == ("3", "0")
            archived_logs = list(Path(tmp).glob("*/*/*.log"))
            assert not archived_logs, f"Idle lines should not reach the archive: {archived_logs}"
        print("✓ Log dropped between cycles test passed")
        self.passed_count += 1

    def test_idle_between_burns_pauses_writing(self):
        """While the device idles with its burn timer at zero, frames are not written; the
        timer counting again starts a fresh cycle even without a combustion time reset"""
        print("\n=== Burn cycle 5: Idle Between Burns Pauses Writing ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            service = self.make_service(tmp, log_topic="burnie/log")
            # The device reboots out of a young burn: the timer drops to zero, which the
            # reset detection rotates on, and the zero frame marks the idle start
            self.send_packet(service, 1, 7000, max_temp=150.0)
            self.send_packet(service, 2, 0, max_temp=22.0)
            assert service.storage.idle is False, "One zero packet is not idle yet"
            assert self.stored_sequences(Path(tmp) / "current_cycle.h5") == [2]
            # Idle: cold frames at timer zero are not written
            self.send_packet(service, 3, 0, max_temp=22.0)
            assert service.storage.idle, "Two zeros in a row are idle"
            self.send_packet(service, 4, 0, max_temp=25.0)
            assert self.stored_sequences(Path(tmp) / "current_cycle.h5") == [2], (
                "Idle frames should not be written"
            )
            assert len(list(Path(tmp).glob("*/*/*.h5"))) == 1, "Nothing archived while idle"

            # Days later a fire is lit: the timer counts again, which starts a fresh cycle
            # even though the timer never dropped
            service._on_log_message(b"INFO code: Detected vent open - engaging temp_control")
            self.send_packet(service, 5, 0, max_temp=25.0)  # reload moment, still zero
            self.send_packet(service, 6, 10, max_temp=180.0)
            assert service.storage.idle is False, "Counting timer ends the idle"
            assert self.stored_sequences(Path(tmp) / "current_cycle.h5") == [6], (
                "The new burn should start a fresh file at its first counting frame"
            )
            archived = sorted(Path(tmp).glob("*/*/*.h5"))
            assert len(archived) == 2, f"Expected the burn and the idle period archived: {archived}"
            assert [self.stored_sequences(a) for a in archived] == [[1], [2]], (
                "The archives should hold the burn frame and the idle-start frame"
            )
            service.storage.close()
            new_rows = self.read_log(Path(tmp) / "current_cycle.log")
            assert [r[3] for r in new_rows] == [
                "INFO code: Detected vent open - engaging temp_control"
            ], "The held reload line should file with the new cycle"
            assert (new_rows[0][1], new_rows[0][2]) == ("6", "10")
        print("✓ Idle between burns pauses writing test passed")
        self.passed_count += 1

    def read_log(self, path):
        return [line.split("\t") for line in Path(path).read_text().splitlines()]

    def run_all_tests(self):
        print("=" * 60)
        print("Burn Cycle Limit Test Suite")
        print("=" * 60)
        try:
            self.test_max_burn_duration_ends_cycle()
            self.test_cold_frame_after_two_hours_ends_cycle()
            self.test_nothing_written_until_next_cycle()
            self.test_log_dropped_between_cycles()
            self.test_idle_between_burns_pauses_writing()
            print("\n" + "=" * 60)
            print(f"✓ All tests passed! ({self.passed_count}/{self.test_count})")
            print("=" * 60)
            return True
        except AssertionError as e:
            print(f"\n✗ Test failed: {e}")
            print(f"Tests passed: {self.passed_count}/{self.test_count}")
            return False
        except Exception as e:
            print(f"\n✗ Unexpected error: {e}")
            import traceback

            traceback.print_exc()
            return False


class TestCameraSidecar:
    """Test cases for ESP32-S3 camera sidecar decoding, HA preview, and synchronized HDF5 storage"""

    MAX_BURN_SECONDS = 6 * 3600
    TEMP_CHECK_AFTER_SECONDS = 2 * 3600

    def __init__(self):
        self.test_count = 0
        self.passed_count = 0

    def make_recording_client(self):
        published = []
        subscribed = []
        client = SimpleNamespace(
            publish=lambda topic, payload, qos=0, retain=False: published.append(
                (topic, payload, qos, retain)
            ),
            subscribe=lambda topic: subscribed.append(topic),
        )
        return client, published, subscribed

    def make_service(self, hdf5_dir, **kwargs):
        service = StoveLinkService(
            mqtt_host="localhost",
            mqtt_port=1883,
            input_topic="burnie/stovelink",
            dynamic_topic="burnie/thermal_camera/dynamic",
            static_topic="burnie/thermal_camera/static",
            static_min_temp=100.0,
            static_max_temp=350.0,
            hdf5_dir=hdf5_dir,
            **kwargs,
        )
        service.storage.open()
        return service

    def send(self, service, client, topic, payload):
        message = SimpleNamespace(topic=topic, payload=payload)
        service._on_message(client, None, message)

    def test_cam_decoder_roundtrip_and_validation(self):
        """StoveLinkCamDecoder unpacks SLCM v1 headers/frames and rejects malformed packets"""
        print("\n=== Camera 1: Decoder Roundtrip & Validation ===")
        self.test_count += 1
        decoder = StoveLinkCamDecoder()
        assert decoder.HEADER_SIZE == 52
        assert decoder.PACKET_SIZE == 3124

        mean_in = np.linspace(0.0, 250.0, 768, dtype=np.float32).reshape(24, 32)
        std_in = np.linspace(0.0, 45.0, 768, dtype=np.float32).reshape(24, 32)
        pkt = make_camera_packet(
            sequence_id=77,
            timestamp_ms=43210,
            burst_duration_ms=1350,
            aec_value=820,
            agc_gain_raw=0x18,
            agc_gain_x100=300,
            burst_frames=14,
            xclk_mhz_x10=100,
            roi=(20, 10, 120, 90),
            rgb_bands=(15, 25, 210, 240, 215, 20, 200, 35, 10),
            sensor_yavg=102,
            mean_frame=mean_in,
            std_frame=std_in,
        )
        decoded = decoder.decode_packet(pkt)
        assert decoded["sequence_id"] == 77
        assert decoded["timestamp_ms"] == 43210
        assert decoded["burst_duration_ms"] == 1350
        assert decoded["aec_value"] == 820
        assert decoded["agc_gain_raw"] == 0x18
        assert decoded["agc_gain"] == 3.0
        assert decoded["burst_frames"] == 14
        assert decoded["xclk_mhz"] == 10.0
        assert decoded["sensor_yavg"] == 102
        assert list(decoded["roi"]) == [20, 10, 120, 90]
        assert decoded["rgb_bands"].shape == (3, 3)
        assert decoded["rgb_bands"][0].tolist() == [15, 25, 210]
        assert decoded["mean_frame"].shape == (24, 32)
        assert decoded["std_frame"].shape == (24, 32)
        assert np.allclose(decoded["mean_frame"], mean_in, atol=0.01)
        assert np.allclose(decoded["std_frame"], std_in, atol=0.01)

        # Validation error cases
        for bad_pkt in (
            b"short",
            make_camera_packet(magic=b"NOPE"),
            make_camera_packet(version=99),
            make_camera_packet(out_size=(16, 12)),
            pkt[:-4],
        ):
            try:
                decoder.decode_packet(bad_pkt)
                raise AssertionError("Malformed camera packet should have raised ValueError")
            except ValueError:
                pass
        print("✓ Camera decoder roundtrip & validation passed")
        self.passed_count += 1

    def test_camera_image_generator_modes(self):
        """CameraImageGenerator supports side_by_side (64x24), mean, and flicker without flipping"""
        print("\n=== Camera 2: Preview Image Modes ===")
        self.test_count += 1
        gen = CameraImageGenerator()
        mean_frame = np.zeros((24, 32), dtype=np.float32)
        mean_frame[:, :16] = 200.0  # Bright left half
        mean_frame[:, 16:] = 20.0   # Dark right half

        std_frame = np.zeros((24, 32), dtype=np.float32)
        std_frame[:, 16:] = 30.0    # Flicker on right half

        sbs = gen.frames_to_rgb(mean_frame, std_frame, mode="side_by_side")
        assert sbs.shape == (24, 64, 3) and sbs.dtype == np.uint8
        # Left panel (mean): bright on left (cols 0..15), dark on right (cols 16..31) — no flip
        assert np.mean(sbs[:, :16, 0]) > 180 and np.mean(sbs[:, 16:32, 0]) < 30
        # Right panel (flicker): blue/cold on left (cols 32..47), red/hot on right (cols 48..63)
        assert np.mean(sbs[:, 32:48, 2]) > 200 and np.mean(sbs[:, 48:, 0]) > 200

        b64 = gen.get_base64_image(mean_frame, std_frame, mode="side_by_side")
        bmp = base64.b64decode(b64)
        assert bmp[:2] == b"BM"
        bmp_w = struct.unpack("<I", bmp[18:22])[0]
        bmp_h = struct.unpack("<I", bmp[22:26])[0]
        assert (bmp_w, bmp_h) == (64, 24), f"Expected 64x24 BMP, got {bmp_w}x{bmp_h}"

        for mode in ("mean", "flicker"):
            rgb = gen.frames_to_rgb(mean_frame, std_frame, mode=mode)
            assert rgb.shape == (24, 32, 3)
            raw = base64.b64decode(gen.get_base64_image(mean_frame, std_frame, mode=mode))
            assert struct.unpack("<II", raw[18:26]) == (32, 24)
        print("✓ Camera preview image modes passed")
        self.passed_count += 1

    def test_thermal_only_backwards_compatibility(self):
        """Without --camera-topic, HDF5 files stay thermal-only with no /optical group"""
        print("\n=== Camera 3: Thermal-Only Backwards Compatibility ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            client, _, subscribed = self.make_recording_client()
            service = self.make_service(tmp)
            service._on_connect(client, None, None, 0)
            assert subscribed == ["burnie/stovelink"]

            self.send(service, client, "burnie/stovelink", make_packet(1, 100))
            service.storage.close()
            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                assert "optical" not in h5
                assert list(h5["sequence_ids"][:]) == [1]
        print("✓ Thermal-only backwards compatibility passed")
        self.passed_count += 1

    def test_synchronized_optical_storage_and_alignment(self):
        """Optical packets are stored in /optical aligned with thermal index, vent, and comb time"""
        print("\n=== Camera 4: Synchronized Optical Storage & Alignment ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            client, published, subscribed = self.make_recording_client()
            service = self.make_service(
                tmp,
                camera_topic="burnie/stovelink_cam",
                camera_preview_topic="burnie/optical_camera/preview",
                camera_preview_mode="side_by_side",
                camera_diagnostic_topic="burnie/optical_camera/state",
            )
            service._on_connect(client, None, None, 0)
            assert "burnie/stovelink_cam" in subscribed

            with mock.patch(
                "stovelink_service.time.time", side_effect=[1000.0, 1010.0, 1012.5]
            ):
                # Optical packet arriving before any thermal frame in this cycle
                self.send(
                    service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=1)
                )
                # Thermal frame #0 arrives
                self.send(
                    service,
                    client,
                    "burnie/stovelink",
                    make_packet(sequence_id=10, combustion_time=120, max_temp=220.0, vent_pct=65.0),
                )
                # Optical packet arriving 2.5 s after thermal frame #0
                self.send(
                    service,
                    client,
                    "burnie/stovelink_cam",
                    make_camera_packet(sequence_id=2, aec_value=310, agc_gain_x100=150),
                )
            service.storage.close()

            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                assert "optical" in h5
                opt = h5["optical"]
                assert opt["mean_frames"].shape == (2, 24, 32)
                assert opt["std_frames"].shape == (2, 24, 32)
                assert list(opt["sequence_ids"][:]) == [1, 2]
                assert list(opt["aec_values"][:]) == [512, 310]
                assert np.allclose(opt["agc_gains"][:], [2.0, 1.5])
                assert list(opt["thermal_index"][:]) == [-1, 0]
                assert list(opt["thermal_sequence_ids"][:]) == [-1, 10]
                assert list(opt["thermal_combustion_times"][:]) == [-1, 120]
                assert np.isnan(opt["thermal_vent_positions"][0])
                assert abs(float(opt["thermal_vent_positions"][1]) - 65.0) < 0.01
                assert np.isnan(opt["thermal_dt_s"][0])
                assert abs(float(opt["thermal_dt_s"][1]) - 2.5) < 0.01

            preview_msgs = [p for p in published if p[0] == "burnie/optical_camera/preview"]
            diag_msgs = [p for p in published if p[0] == "burnie/optical_camera/state"]
            assert len(preview_msgs) == 2
            assert base64.b64decode(preview_msgs[-1][1])[:2] == b"BM"
            diag = json.loads(diag_msgs[-1][1])
            assert diag["sequence_id"] == 2
            assert diag["aec_value"] == 310
            assert diag["thermal_index"] == 0
            assert diag["thermal_combustion_time"] == 120
            assert diag["thermal_dt_s"] == 2.5
        print("✓ Synchronized optical storage & alignment passed")
        self.passed_count += 1

    def test_camera_rotates_and_pauses_with_burn_cycle(self):
        """Optical frames archive with the burn cycle, pause while idle/ended, and reset alignment"""
        print("\n=== Camera 5: Rotation & Pause Lockstep With Burn Cycle ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            client, published, _ = self.make_recording_client()
            service = self.make_service(
                tmp,
                camera_topic="burnie/stovelink_cam",
                camera_preview_topic="burnie/optical_camera/preview",
            )
            # Active burn #1
            self.send(
                service, client, "burnie/stovelink", make_packet(1, 100, max_temp=200.0)
            )
            self.send(
                service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=101)
            )
            # Burn ends (cold after 2h)
            self.send(
                service,
                client,
                "burnie/stovelink",
                make_packet(2, self.TEMP_CHECK_AFTER_SECONDS + 10, max_temp=40.0),
            )
            assert not service.storage.is_open
            archived = list(Path(tmp).glob("*/*/*.h5"))
            assert len(archived) == 1
            with h5py.File(archived[0], "r") as h5:
                assert list(h5["sequence_ids"][:]) == [1, 2]
                assert list(h5["optical/sequence_ids"][:]) == [101]
                assert list(h5["optical/thermal_index"][:]) == [0]

            # Between burns: camera packets still publish live preview, but nothing written
            pre_count = len([p for p in published if p[0] == "burnie/optical_camera/preview"])
            self.send(
                service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=102)
            )
            post_count = len([p for p in published if p[0] == "burnie/optical_camera/preview"])
            assert post_count == pre_count + 1, "Live preview should keep publishing between burns"
            assert not (Path(tmp) / "current_cycle.h5").exists()

            # New cycle starts via combustion time reset
            self.send(service, client, "burnie/stovelink", make_packet(3, 0, max_temp=180.0))
            self.send(
                service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=103)
            )
            # Two zeros in a row -> idle: camera frames paused
            self.send(service, client, "burnie/stovelink", make_packet(4, 0, max_temp=25.0))
            assert service.storage.idle
            self.send(
                service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=104)
            )
            service.storage.close()

            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                assert list(h5["sequence_ids"][:]) == [3]
                assert list(h5["optical/sequence_ids"][:]) == [103]
                assert list(h5["optical/thermal_index"][:]) == [0]
                assert list(h5["optical/thermal_sequence_ids"][:]) == [3]
        print("✓ Rotation & pause lockstep with burn cycle passed")
        self.passed_count += 1

    def test_camera_failed_write_retried(self):
        """Transient HDF5 write failure queues camera packets and flushes them on next write"""
        print("\n=== Camera 6: Failed Camera Write Retried ===")
        self.test_count += 1
        with tempfile.TemporaryDirectory() as tmp:
            client, _, _ = self.make_recording_client()
            service = self.make_service(tmp, camera_topic="burnie/stovelink_cam")
            real_file = h5py.File
            calls = {"n": 0}

            def busy_once(*args, **kwargs):
                calls["n"] += 1
                if calls["n"] == 1:
                    raise PermissionError(13, "Permission denied")
                return real_file(*args, **kwargs)

            with mock.patch("stovelink_service.h5py.File", side_effect=busy_once):
                self.send(
                    service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=1)
                )
                assert len(service.storage.pending_camera) == 1
                self.send(
                    service, client, "burnie/stovelink_cam", make_camera_packet(sequence_id=2)
                )

            with h5py.File(Path(tmp) / "current_cycle.h5", "r") as h5:
                assert list(h5["optical/sequence_ids"][:]) == [1, 2]
            assert not service.storage.pending_camera
            service.storage.close()
        print("✓ Failed camera write retried passed")
        self.passed_count += 1

    def run_all_tests(self):
        print("=" * 60)
        print("Camera Sidecar Ingestion Test Suite")
        print("=" * 60)
        try:
            self.test_cam_decoder_roundtrip_and_validation()
            self.test_camera_image_generator_modes()
            self.test_thermal_only_backwards_compatibility()
            self.test_synchronized_optical_storage_and_alignment()
            self.test_camera_rotates_and_pauses_with_burn_cycle()
            self.test_camera_failed_write_retried()
            print("\n" + "=" * 60)
            print(f"✓ All tests passed! ({self.passed_count}/{self.test_count})")
            print("=" * 60)
            return True
        except AssertionError as e:
            print(f"\n✗ Test failed: {e}")
            print(f"Tests passed: {self.passed_count}/{self.test_count}")
            return False
        except Exception as e:
            print(f"\n✗ Unexpected error: {e}")
            import traceback

            traceback.print_exc()
            return False


if __name__ == "__main__":
    success = TestThermalImageGenerator().run_all_tests()
    success = TestDeviceLog().run_all_tests() and success
    success = TestBurnCycle().run_all_tests() and success
    success = TestCameraSidecar().run_all_tests() and success
    sys.exit(0 if success else 1)
