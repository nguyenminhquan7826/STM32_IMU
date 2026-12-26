import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"tools"))
import bench_motion_v114d as b


def rows(yaw_delta=0, distance=0):
    data=[]
    for i in range(375):
        stage="baseline" if i<125 else "motion" if i<250 else "settle"
        f=min(1,max(0,(i-125)/125))
        moving=125<i<250
        ms=(0xffffef00+i*40)&0xffffffff
        count=round(distance*f/b.METRES_PER_COUNT)
        if data:
            dc=count-data[-1]["total_ticks"]
        else:
            dc=0
        data.append(dict(stage=stage,yaw=(359+yaw_delta*f)%360,
                         gz=yaw_delta/5 if moving else 0,
                         total_ticks=count,delta_ticks=dc,
                         speed=distance/5 if moving else 0,
                         imu_ms=ms,enc_ms=ms,cal=0x30))
    return data


class MotionTest(unittest.TestCase):
    def test_yaw_wrap_both_signs(self):
        for d in (-90,90):
            r=b.summarize(rows(yaw_delta=d),"yaw",90)
            self.assertAlmostEqual(r["yaw_delta_deg"],d)
            self.assertAlmostEqual(r["magnitude_error"],0)
            self.assertLess(abs(r["gyro_z_integral_deg"]-d),1)

    def test_encoder_distance_and_timestamp_wrap(self):
        r=b.summarize(rows(distance=1),"encoder",1)
        self.assertLess(abs(r["encoder_distance_m"]-1),b.METRES_PER_COUNT)
        self.assertLess(abs(r["velocity_integral_m"]-1),.01)
        self.assertGreater(r["encoder_counts_signed"],0)

    def test_moving_endpoint_rejected(self):
        data=rows()
        data[-1]["speed"]=.1
        with self.assertRaises(ValueError):
            b.summarize(data,"encoder",1)

    def test_bad_timestamp_rejected(self):
        data=rows()
        data[180]["imu_ms"]=data[179]["imu_ms"]
        with self.assertRaises(ValueError):
            b.summarize(data,"yaw",90)


if __name__=="__main__":
    unittest.main()
