"""Actual file/hash boundary tests; no claim of a live ROS acquisition."""
import ast
import copy
import hashlib
import os
from pathlib import Path
import re
import stat
import tempfile
import unittest
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/rosbag_recorder.py'

class RecorderPartsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        tree = ast.parse(SCRIPT.read_text())
        function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'publish_parts')
        self.ns = dict(os=os, re=re, stat=stat, hashlib=hashlib, output_directory=str(self.root))
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(SCRIPT), 'exec'), self.ns)
        self.publish = self.ns['publish_parts']
    def document(self):
        entries=[]
        for name,data in [('record-part01.bag',b'closed one'),('record-part02.bag',b'closed two')]:
            (self.root/name).write_bytes(data)
            entries.append(dict(name=name,state='finalized',sizeBytes=len(data)))
        (self.root/'pending.bag.active').write_bytes(b'partial')
        entries.append(dict(name='pending.bag.active',state='partial',sizeBytes=7))
        return dict(targetId='accepted-agent',slotId='selected',archiveFinalizationState='finalized',status='completed',bagFiles=entries)
    def test_real_multiple_volumes_hash_once_and_warm_opens_zero(self):
        doc=self.document();real_open=os.open;opened=[]
        def count(path,*args): opened.append(path);return real_open(path,*args)
        with patch.object(os,'open',count):
            self.publish(doc);self.publish(doc)
        self.assertEqual(len(opened),2)
        self.assertEqual(len(doc['parts']),2)
        self.assertEqual(doc['parts'][0]['sha256'],hashlib.sha256(b'closed one').hexdigest())
        self.assertEqual(doc['parts'][1]['sourcePath'],str(self.root/'record-part02.bag'))
        self.assertEqual(doc['parts'][0]['targetId'],'accepted-agent')
    def test_changed_same_size_and_restored_mtime_is_rejected(self):
        doc=self.document();self.publish(doc);p=self.root/'record-part01.bag';old=p.stat()
        p.write_bytes(b'changed!!!');os.utime(p,ns=(old.st_atime_ns,old.st_mtime_ns))
        with self.assertRaisesRegex(RuntimeError,'changed'):
            self.publish(doc)
    def test_partial_failed_and_shared_scope_are_not_fabricated(self):
        doc=self.document();doc.pop('slotId');doc['slotIds']=['one','two'];self.publish(doc)
        self.assertEqual({part['slotId'] for part in doc['parts']},{''})
        doc['status']='failed'
        with patch.object(os,'open',side_effect=AssertionError('failed capture payload read')): self.publish(doc)
        self.assertEqual(doc['parts'],[])
    def test_symlink_replacement_is_rejected(self):
        doc=self.document();p=self.root/'record-part01.bag';p.unlink();p.symlink_to(self.root/'record-part02.bag')
        with self.assertRaisesRegex(RuntimeError,'identity changed'): self.publish(doc)

    def test_multipart_bag_v2_aggregates_topic_counts_and_first_sample_without_extra_opens(self):
        import copy as copy_mod
        import struct as struct_mod

        tree = ast.parse(SCRIPT.read_text())
        wanted = {'_parse_bag_header_fields', '_read_bag_record_header', 'inspect_bag_index',
                  'clock_sample_in_index', 'is_safety_critical_topic', 'publish_parts'}
        assigns = {'SAFETY_CRITICAL_EXACT_TOPICS', 'SAFETY_CRITICAL_TOPIC_SUFFIXES'}
        nodes = [n for n in tree.body
                 if (isinstance(n, ast.FunctionDef) and n.name in wanted)
                 or (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in assigns for t in n.targets))]
        ns = dict(os=os, re=re, stat=stat, hashlib=hashlib, struct=struct_mod, copy=copy_mod,
                  output_directory=str(self.root))
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SCRIPT), 'exec'), ns)
        publish_with_index = ns['publish_parts']

        def make_bag(path, conns):
            def rec(fields, data):
                hdr = b''.join(struct_mod.pack('<I', len(k) + 1 + len(v)) + k + b'=' + v for k, v in fields)
                return struct_mod.pack('<I', len(hdr)) + hdr + struct_mod.pack('<I', len(data)) + data
            def tpack(ns_val):
                return struct_mod.pack('<II', ns_val // 10**9, ns_val % 10**9)
            conn_recs = b''
            idx_recs = b''
            pairs = b''
            stamps_all = []
            for cid, topic, dtype, stamps in conns:
                cdata = b''.join(struct_mod.pack('<I', len(k) + 1 + len(v)) + k + b'=' + v for k, v in (
                    (b'topic', topic.encode()), (b'type', dtype.encode()), (b'md5sum', b'0'), (b'message_definition', b'')
                ))
                conn_recs += rec([(b'op', b'\x07'), (b'conn', struct_mod.pack('<I', cid)), (b'topic', topic.encode())], cdata)
                idx_recs += rec([(b'op', b'\x04'), (b'ver', struct_mod.pack('<I', 1)),
                                 (b'conn', struct_mod.pack('<I', cid)), (b'count', struct_mod.pack('<I', len(stamps)))],
                                b''.join(tpack(s) + struct_mod.pack('<I', 0) for s in stamps))
                pairs += struct_mod.pack('<II', cid, len(stamps))
                stamps_all.extend(stamps)
            chunk = rec([(b'op', b'\x05'), (b'compression', b'none'), (b'size', struct_mod.pack('<I', len(conn_recs)))], conn_recs)
            magic = b'#ROSBAG V2.0\n'
            stub = rec([(b'op', b'\x03'), (b'index_pos', struct_mod.pack('<Q', 0)),
                        (b'conn_count', struct_mod.pack('<I', len(conns))), (b'chunk_count', struct_mod.pack('<I', 1))], b'')
            chunk_pos = len(magic) + len(stub)
            index_pos = chunk_pos + len(chunk) + len(idx_recs)
            hdr = rec([(b'op', b'\x03'), (b'index_pos', struct_mod.pack('<Q', index_pos)),
                       (b'conn_count', struct_mod.pack('<I', len(conns))), (b'chunk_count', struct_mod.pack('<I', 1))], b'')
            cinfo = rec([(b'op', b'\x06'), (b'ver', struct_mod.pack('<I', 1)), (b'chunk_pos', struct_mod.pack('<Q', chunk_pos)),
                         (b'start_time', tpack(min(stamps_all))), (b'end_time', tpack(max(stamps_all))),
                         (b'count', struct_mod.pack('<I', len(conns)))], pairs)
            path.write_bytes(magic + hdr + chunk + idx_recs + conn_recs + cinfo)

        p1 = self.root / 'multi-part01.bag'
        p2 = self.root / 'multi-part02.bag'
        make_bag(p1, [(0, '/uav1/mavros/state', 'mavros_msgs/State', [1000000000500, 1000000000900])])
        make_bag(p2, [(0, '/uav1/mavros/state', 'mavros_msgs/State', [1000000000200, 1000000001200, 1000000001500])])
        doc = {
            'targetId': 'edge-01',
            'slotId': 'px4-01',
            'archiveFinalizationState': 'finalized',
            'status': 'completed',
            'topics': ['/uav1/mavros/state', '/uav1/mavros/battery'],
            'bagFiles': [
                {'name': p1.name, 'state': 'finalized', 'sizeBytes': p1.stat().st_size},
                {'name': p2.name, 'state': 'finalized', 'sizeBytes': p2.stat().st_size},
            ],
        }
        real_open = os.open
        opened = []
        def count_open(path, *args):
            opened.append(path)
            return real_open(path, *args)
        with patch.object(os, 'open', count_open):
            publish_with_index(doc)
            publish_with_index(doc)
        self.assertEqual(len(opened), 2)
        cov = doc['topicCoverage']
        self.assertEqual(cov['evidence'], 'finalized-bag-index')
        self.assertEqual(cov['observedSampleTopics'], ['/uav1/mavros/state'])
        self.assertEqual(cov['zeroSampleTopics'], ['/uav1/mavros/battery'])
        self.assertEqual(cov['missingSafetyCriticalTopics'], ['/uav1/mavros/battery'])
        self.assertEqual(cov['topics']['/uav1/mavros/state']['sampleCount'], 5)
        self.assertEqual(cov['topics']['/uav1/mavros/state']['firstSampleTimeNs'], '1000000000200')
        self.assertEqual(cov['topics']['/uav1/mavros/battery']['sampleCount'], 0)
        self.assertIs(cov['indexScanComplete'], True)
        self.assertIsNone(cov['indexScanTruncatedReason'])

    def _load_bag_inspector_ns(self, **overrides):
        import copy as copy_mod
        import struct as struct_mod

        tree = ast.parse(SCRIPT.read_text())
        wanted = {'_parse_bag_header_fields', '_read_bag_record_header', 'inspect_bag_index',
                  'clock_sample_in_index', 'is_safety_critical_topic', 'publish_parts'}
        assigns = {'SAFETY_CRITICAL_EXACT_TOPICS', 'SAFETY_CRITICAL_TOPIC_SUFFIXES',
                   'MAX_INDEX_SCAN_RECORDS', 'MAX_CHUNK_INDEX_RECORDS', 'MAX_INDEX_SCAN_BYTES'}
        nodes = [n for n in tree.body
                 if (isinstance(n, ast.FunctionDef) and n.name in wanted)
                 or (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in assigns for t in n.targets))]
        ns = dict(os=os, re=re, stat=stat, hashlib=hashlib, struct=struct_mod, copy=copy_mod,
                  output_directory=str(self.root))
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SCRIPT), 'exec'), ns)
        ns.update(overrides)
        return ns

    @staticmethod
    def _build_bag_v2_bytes(conns, *, omit_index_for_cids=(), index_pos_override=None, truncate_tail_bytes=0,
                            extra_chunks=0):
        import struct as struct_mod

        def rec(fields, data):
            hdr = b''.join(struct_mod.pack('<I', len(k) + 1 + len(v)) + k + b'=' + v for k, v in fields)
            return struct_mod.pack('<I', len(hdr)) + hdr + struct_mod.pack('<I', len(data)) + data

        def tpack(ns_val):
            return struct_mod.pack('<II', ns_val // 10**9, ns_val % 10**9)

        conn_recs = b''
        idx_recs = b''
        pairs = b''
        stamps_all = []
        for cid, topic, dtype, stamps in conns:
            cdata = b''.join(struct_mod.pack('<I', len(k) + 1 + len(v)) + k + b'=' + v for k, v in (
                (b'topic', topic.encode()), (b'type', dtype.encode()), (b'md5sum', b'0'), (b'message_definition', b'')
            ))
            conn_recs += rec([(b'op', b'\x07'), (b'conn', struct_mod.pack('<I', cid)), (b'topic', topic.encode())], cdata)
            if cid not in omit_index_for_cids:
                idx_recs += rec([(b'op', b'\x04'), (b'ver', struct_mod.pack('<I', 1)),
                                 (b'conn', struct_mod.pack('<I', cid)), (b'count', struct_mod.pack('<I', len(stamps)))],
                                b''.join(tpack(s) + struct_mod.pack('<I', 0) for s in stamps))
            pairs += struct_mod.pack('<II', cid, len(stamps))
            stamps_all.extend(stamps)
        chunk = rec([(b'op', b'\x05'), (b'compression', b'none'), (b'size', struct_mod.pack('<I', len(conn_recs)))], conn_recs)
        magic = b'#ROSBAG V2.0\n'
        total_chunks = 1 + extra_chunks
        stub = rec([(b'op', b'\x03'), (b'index_pos', struct_mod.pack('<Q', 0)),
                    (b'conn_count', struct_mod.pack('<I', len(conns))), (b'chunk_count', struct_mod.pack('<I', total_chunks))], b'')
        chunk_positions = []
        body = b''
        cursor = len(magic) + len(stub)
        for _ in range(total_chunks):
            chunk_positions.append(cursor)
            body += chunk + idx_recs
            cursor += len(chunk) + len(idx_recs)
        index_pos = cursor if index_pos_override is None else index_pos_override
        hdr = rec([(b'op', b'\x03'), (b'index_pos', struct_mod.pack('<Q', index_pos)),
                   (b'conn_count', struct_mod.pack('<I', len(conns))), (b'chunk_count', struct_mod.pack('<I', total_chunks))], b'')
        cinfos = b''
        for pos in chunk_positions:
            cinfos += rec([(b'op', b'\x06'), (b'ver', struct_mod.pack('<I', 1)), (b'chunk_pos', struct_mod.pack('<Q', pos)),
                           (b'start_time', tpack(min(stamps_all))), (b'end_time', tpack(max(stamps_all))),
                           (b'count', struct_mod.pack('<I', len(conns)))], pairs)
        raw = magic + hdr + body + conn_recs + cinfos
        if truncate_tail_bytes > 0:
            raw = raw[:-truncate_tail_bytes]
        return raw

    def test_multi_topic_chunk_preserves_distinct_timestamps_and_never_fabricates_chunk_start(self):
        ns = self._load_bag_inspector_ns()
        bag_path = self.root / 'multi-topic.bag'
        # Three topics in ONE chunk: topic 0 and topic 1 have distinct op=0x04 index
        # timestamps/counts; topic 2 has counts in chunk_info but no op=0x04 index record.
        bag_bytes = self._build_bag_v2_bytes(
            [
                (0, '/uav1/mavros/state', 'mavros_msgs/State', [1700000002500000000, 1700000002100000000, 1700000002900000000]),
                (1, '/uav1/pose', 'geometry_msgs/PoseStamped', [1700000001000000000, 1700000001400000000]),
                (2, '/uav1/mavros/imu/data', 'sensor_msgs/Imu', [1700000003000000000, 1700000003100000000, 1700000003200000000, 1700000003300000000]),
            ],
            omit_index_for_cids=(2,),
        )
        bag_path.write_bytes(bag_bytes)
        with bag_path.open('rb') as stream:
            summary = ns['inspect_bag_index'](stream)
        self.assertIsNotNone(summary)
        self.assertIs(summary['indexScanComplete'], True)
        self.assertIsNone(summary['indexScanTruncatedReason'])
        self.assertEqual(summary['topicCounts'], {
            '/uav1/mavros/state': 3,
            '/uav1/pose': 2,
            '/uav1/mavros/imu/data': 4,
        })
        # Topic 0 gets its own earliest timestamp (NOT topic 1's chunk start time).
        self.assertEqual(summary['topicFirstSampleNs']['/uav1/mavros/state'], '1700000002100000000')
        self.assertEqual(summary['topicFirstSampleNs']['/uav1/pose'], '1700000001000000000')
        # Topic 2 has no op=0x04 index record -> MUST stay unknown, NEVER chunk start_time!
        self.assertNotIn('/uav1/mavros/imu/data', summary['topicFirstSampleNs'])

        doc = {
            'targetId': 'edge-01',
            'slotId': 'px4-01',
            'archiveFinalizationState': 'finalized',
            'status': 'completed',
            'topics': ['/uav1/mavros/state', '/uav1/pose', '/uav1/mavros/imu/data'],
            'bagFiles': [{'name': bag_path.name, 'state': 'finalized', 'sizeBytes': bag_path.stat().st_size}],
        }
        ns['publish_parts'](doc)
        cov = doc['topicCoverage']
        self.assertIs(cov['indexScanComplete'], True)
        self.assertEqual(cov['topics']['/uav1/mavros/state']['sampleCount'], 3)
        self.assertEqual(cov['topics']['/uav1/mavros/state']['firstSampleTimeNs'], '1700000002100000000')
        self.assertEqual(cov['topics']['/uav1/pose']['sampleCount'], 2)
        self.assertEqual(cov['topics']['/uav1/pose']['firstSampleTimeNs'], '1700000001000000000')
        self.assertEqual(cov['topics']['/uav1/mavros/imu/data']['sampleCount'], 4)
        self.assertIsNone(cov['topics']['/uav1/mavros/imu/data']['firstSampleTimeNs'])

    def test_eof_truncated_or_eof_positioned_bag_index_is_rejected(self):
        ns = self._load_bag_inspector_ns()
        conns = [(0, '/uav1/mavros/state', 'mavros_msgs/State', [1700000001000000000, 1700000001200000000])]
        full = self._build_bag_v2_bytes(conns)

        # (a) Truncated mid-record at EOF inside trailing chunk_info.
        mid_trunc = self.root / 'mid-trunc.bag'
        mid_trunc.write_bytes(full[:-5])
        with mid_trunc.open('rb') as stream:
            self.assertIsNone(ns['inspect_bag_index'](stream))

        # (b) Index positioned exactly at EOF (0 trailing index bytes).
        eof_index_base = self._build_bag_v2_bytes(conns)
        eof_pos = len(eof_index_base)
        eof_index_bytes = self._build_bag_v2_bytes(conns, index_pos_override=eof_pos)
        eof_bag = self.root / 'eof-index.bag'
        eof_bag.write_bytes(eof_index_bytes)
        with eof_bag.open('rb') as stream:
            self.assertIsNone(ns['inspect_bag_index'](stream))

        # (c) Unindexed bag (index_pos == 0).
        unindexed_bag = self.root / 'unindexed.bag'
        unindexed_bag.write_bytes(self._build_bag_v2_bytes(conns, index_pos_override=0))
        with unindexed_bag.open('rb') as stream:
            self.assertIsNone(ns['inspect_bag_index'](stream))

        # (d) publish_parts must NOT fabricate zero-sample topicCoverage for a truncated bag.
        doc = {
            'targetId': 'edge-01',
            'slotId': 'px4-01',
            'archiveFinalizationState': 'finalized',
            'status': 'completed',
            'topics': ['/uav1/mavros/state', '/uav1/mavros/battery'],
            'bagFiles': [{'name': mid_trunc.name, 'state': 'finalized', 'sizeBytes': mid_trunc.stat().st_size}],
        }
        ns['publish_parts'](doc)
        self.assertNotIn('topicCoverage', doc)

    def test_scan_limit_and_byte_budget_truncation_report_incomplete_without_fabricated_zeroes(self):
        conns = [
            (0, '/uav1/mavros/state', 'mavros_msgs/State', [1700000001000000000, 1700000001100000000]),
            (1, '/uav1/pose', 'geometry_msgs/PoseStamped', [1700000002000000000, 1700000002200000000]),
        ]
        bag_path = self.root / 'budgeted.bag'
        bag_path.write_bytes(self._build_bag_v2_bytes(conns, extra_chunks=3))

        # (a) Aggregate byte budget exceeded -> explicit incomplete scan, no fabricated zeroes or timestamps.
        ns_budget = self._load_bag_inspector_ns(MAX_INDEX_SCAN_BYTES=120)
        with bag_path.open('rb') as stream:
            summary = ns_budget['inspect_bag_index'](stream)
        self.assertIsNotNone(summary)
        self.assertIs(summary['indexScanComplete'], False)
        self.assertEqual(summary['indexScanTruncatedReason'], 'index_byte_budget_exceeded')
        self.assertLessEqual(summary['indexScanBytesRead'], 120)
        self.assertEqual(summary['topicFirstSampleNs'], {})

        doc = {
            'targetId': 'edge-01',
            'slotId': 'px4-01',
            'archiveFinalizationState': 'finalized',
            'status': 'completed',
            'topics': ['/uav1/mavros/state', '/uav1/pose', '/uav1/mavros/battery'],
            'bagFiles': [{'name': bag_path.name, 'state': 'finalized', 'sizeBytes': bag_path.stat().st_size}],
        }
        ns_budget['publish_parts'](doc)
        cov = doc['topicCoverage']
        self.assertEqual(cov['evidence'], 'finalized-bag-index-incomplete')
        self.assertIs(cov['indexScanComplete'], False)
        self.assertEqual(cov['indexScanTruncatedReason'], 'index_byte_budget_exceeded')
        self.assertIsNone(cov['zeroSampleTopics'])
        self.assertIsNone(cov['missingSafetyCriticalTopics'])
        for topic in ('/uav1/mavros/state', '/uav1/pose', '/uav1/mavros/battery'):
            self.assertIsNone(cov['topics'][topic]['sampleCount'])
            self.assertIsNone(cov['topics'][topic]['firstSampleTimeNs'])
            self.assertEqual(cov['topics'][topic]['coverageStatus'], 'incomplete')

        # (b) Index record limit exceeded -> explicit incomplete scan.
        ns_rec_limit = self._load_bag_inspector_ns(MAX_INDEX_SCAN_RECORDS=2)
        with bag_path.open('rb') as stream:
            rec_summary = ns_rec_limit['inspect_bag_index'](stream)
        self.assertIsNotNone(rec_summary)
        self.assertIs(rec_summary['indexScanComplete'], False)
        self.assertEqual(rec_summary['indexScanTruncatedReason'], 'index_record_limit_exceeded')
        self.assertEqual(rec_summary['topicFirstSampleNs'], {})

        # (c) Per-chunk index record limit exceeded -> explicit incomplete scan.
        ns_chunk_limit = self._load_bag_inspector_ns(MAX_CHUNK_INDEX_RECORDS=1)
        with bag_path.open('rb') as stream:
            chunk_summary = ns_chunk_limit['inspect_bag_index'](stream)
        self.assertIsNotNone(chunk_summary)
        self.assertIs(chunk_summary['indexScanComplete'], False)
        self.assertEqual(chunk_summary['indexScanTruncatedReason'], 'chunk_index_record_limit_exceeded')
        self.assertEqual(chunk_summary['topicFirstSampleNs'], {})

if __name__=='__main__': unittest.main()
