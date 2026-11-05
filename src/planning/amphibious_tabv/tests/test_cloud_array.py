import struct
import unittest
from types import SimpleNamespace
import numpy as np
from amphibious_tabv.cloud_array import xyz_array, xyz_bytes


class CloudArrayTests(unittest.TestCase):
    def message(self, endian=False):
        return SimpleNamespace(fields=[SimpleNamespace(name=name, datatype=7, count=1, offset=offset) for name,offset in (('x',4),('y',8),('z',12))],
                               is_bigendian=endian, point_step=16, width=1, height=2, row_step=20,
                               data=b''.join(struct.pack(('>' if endian else '<')+'ffff',0,first,2,3)+b'pad!' for first in (1,4)))

    def test_padding_offsets_and_endianness(self):
        for endian in (False,True):
            np.testing.assert_array_equal(xyz_array(self.message(endian)),[[1,2,3],[4,2,3]])

    def test_packing_empty_and_finite_filter(self):
        self.assertEqual(xyz_bytes([]),(0,b''))
        count,data=xyz_bytes([[1,2,3]])
        self.assertEqual(count,1)
        self.assertEqual(struct.unpack('<fff',data),(1,2,3))
        message=self.message()
        message.data=struct.pack('<ffff',0,float('nan'),2,3)+b'pad!'+message.data[20:]
        np.testing.assert_array_equal(xyz_array(message),[[4,2,3]])

    def test_malformed_cloud_rejected(self):
        message=self.message()
        message.fields[0].datatype=8
        with self.assertRaises(ValueError): xyz_array(message)
        message=self.message()
        message.data=b''
        with self.assertRaises(ValueError): xyz_array(message)
