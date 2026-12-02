"""Raw board-contact recording tests. Synthetic values only, no robot or SSH."""
import contextlib
import io
import json
import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch

from calibration import gripper_TCP_calibration as tcp


class BoardRecordingTests(unittest.TestCase):
    def test_templates_have_five_slots_for_every_board_corner(self):
        expected = {(row, col, pose) for row in range(1, 10)
                    for col in range(1, 7) for pose in range(1, 6)}
        self.assertEqual(set(tcp.RECORDS), expected)
        self.assertTrue(all(len(v) == 12 for v in tcp.RECORDS.values()))
        # Tables may legitimately contain real observations after tomorrow's collection.

    def test_main_saves_empty_raw_template_without_solving(self):
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(tcp, 'RECORDS', {}), \
                patch.object(tcp, 'SAMPLE_NOTES', {}), \
                contextlib.redirect_stdout(io.StringIO()):
            output = Path(tmp) / 'records.json'
            tcp.main(['--output', str(output)])
            self.assertTrue(output.is_file())
            saved = json.loads(output.read_text())
        self.assertEqual(saved['mode'], 'raw_recording_only')
        self.assertEqual(saved['summary']['expected_samples'], 270)
        self.assertEqual(saved['summary']['paired_samples'], 0)
        self.assertEqual(len(saved['samples']), 270)
        self.assertEqual(saved['samples'][-1]['index'], [9, 6, 5])
        self.assertNotIn('controller_get_coords', saved)

    def test_partial_collection_preserves_paired_and_unpaired_raw_values(self):
        # Explicit synthetic numbers; these are not robot measurements.
        q = [1.0, -42.0, 3.0, -41.0, 5.0, 46.0]
        c = [101.0, -52.0, 203.0, 170.0, -5.0, 60.0]
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(tcp, 'RECORDS', {(1, 1, 1): q + c, (9, 6, 5): q + [None] * 6}), \
                patch.object(tcp, 'SAMPLE_NOTES', {(1, 1, 1): 'synthetic contact fixture'}), \
                patch.object(tcp, 'pivot', side_effect=AssertionError('must not solve')), \
                patch.object(tcp, 'compare_frames', side_effect=AssertionError('must not compare frames')), \
                contextlib.redirect_stdout(io.StringIO()):
            output = Path(tmp) / 'partial.json'
            tcp.main(['--output', str(output)])
            saved = json.loads(output.read_text())
        self.assertEqual(saved['summary']['paired_samples'], 1)
        self.assertEqual(saved['summary']['partial_samples'], 1)
        self.assertEqual(saved['samples'][0]['angles_deg'], q)
        self.assertEqual(saved['samples'][0]['coords_mm_deg'], c)
        self.assertEqual(saved['samples'][0]['note'], 'synthetic contact fixture')
        self.assertEqual(saved['samples'][-1]['angles_deg'], q)
        self.assertIsNone(saved['samples'][-1]['coords_mm_deg'])
        self.assertEqual(saved['samples'][-1]['status'], 'angles_only')
        self.assertIsNone(saved['session_info']['pen_extrinsics'])
        self.assertIsNone(saved['session_info']['reference_frame'])

    def test_invalid_index_or_non_numeric_readback_is_rejected(self):
        q = [1, 2, 3, 4, 5, 6]
        invalid = [
            {(1, 1): q}, {(10, 1, 1): q}, {(1, 7, 1): q}, {(1, 1, 6): q},
            {(0, 1, 1): None}, {(1, 1, 1): q[:5]},
            {(1, 1, 1): [1, 2, 3, 4, 5, float('nan')]},
            {(1, 1, 1): [1, 2, 3, 4, 5, float('inf')]},
            {(1, 1, 1): ['1', '2', '3', '4', '5', '6']},
            {(1, 1, 1): [True, 2, 3, 4, 5, 6]},
        ]
        for table in invalid:
            with self.subTest(table=table), self.assertRaises(ValueError):
                tcp.check_input(table, 'JOINTS')

    def test_full_synthetic_collection_exports_all_270_pairs(self):
        keys = [(r, c, p) for r in range(1, 10) for c in range(1, 7) for p in range(1, 6)]
        # Pure export fixture, not a physical calibration or an accuracy claim.
        angles = {k: [float(k[0]), float(k[1]), float(k[2]), -40., 0., 45.] for k in keys}
        coords = {k: [100., 50., 200., 180., 0., float(k[2])] for k in keys}
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(tcp, 'RECORDS', {k: angles[k] + coords[k] for k in keys}), \
                patch.object(tcp, 'SAMPLE_NOTES', {}), \
                contextlib.redirect_stdout(io.StringIO()):
            output = Path(tmp) / 'full.json'
            tcp.main(['--output', str(output)])
            saved = json.loads(output.read_text())
        self.assertEqual(saved['summary']['paired_samples'], 270)
        self.assertEqual(saved['summary']['partial_samples'], 0)
        self.assertEqual(saved['summary']['empty_samples'], 0)
        self.assertEqual([s['index'] for s in saved['samples']], [list(k) for k in keys])
        for sample in saved['samples']:
            key = tuple(sample['index'])
            self.assertEqual(sample['angles_deg'], angles[key])
            self.assertEqual(sample['coords_mm_deg'], coords[key])

    def test_existing_output_is_never_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(tcp, 'RECORDS', {}), \
                contextlib.redirect_stdout(io.StringIO()):
            output = Path(tmp) / 'protected.json'
            output.write_text('protected previous session\n')
            with self.assertRaises(FileExistsError):
                tcp.main(['--output', str(output)])
            self.assertEqual(output.read_text(), 'protected previous session\n')

    def test_one_twelve_value_record_exports_both_readbacks_in_order(self):
        self.assertTrue(hasattr(tcp, 'RECORDS'), 'need one combined 12-value recording table')
        # Synthetic format fixture only, not a measurement.
        values = [1., -42., 3., -41., 5., 46., 101., -52., 203., 170., -5., 60.]
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(tcp, 'RECORDS', {(1, 1, 1): values}), \
                patch.object(tcp, 'SAMPLE_NOTES', {}), \
                contextlib.redirect_stdout(io.StringIO()):
            output = Path(tmp) / 'combined.json'
            tcp.main(['--output', str(output)])
            saved = json.loads(output.read_text())
        self.assertEqual(saved['samples'][0]['angles_deg'], values[:6])
        self.assertEqual(saved['samples'][0]['coords_mm_deg'], values[6:])
        self.assertEqual(saved['summary']['paired_samples'], 1)

    def test_malformed_combined_rows_are_rejected(self):
        invalid = [
            {(1, 1, 1): [1.] * 11},
            {(1, 1, 1): [1.] * 13},
            {(1, 1, 1): [1.] * 5 + [None] + [2.] * 6},
            {(1, 1, 1): [1.] * 6 + [2.] * 5 + [float('nan')]},
            {(1, 1, 1): [True] + [1.] * 11},
            {(9, 7, 1): [None] * 12},
        ]
        for records in invalid:
            with self.subTest(records=records), self.assertRaises(ValueError):
                tcp.split_records(records)
        joints, coords = tcp.split_records({(1, 1, 1): [None] * 6 + [2.] * 6})
        self.assertEqual(joints, {})
        self.assertEqual(coords[(1, 1, 1)].tolist(), [2.] * 6)


if __name__ == '__main__':
    unittest.main()
