import csv
import math
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from analyze import calculate,analyze,read_streams


def test_start_frame_alignment():
    # Truth is world-shifted and rotated relative to wheel odometry.
    gt=[(i,5.,-2.+.1*i,math.pi/2, .1,0.,'STRAIGHT_FWD') for i in range(1,11)]
    odom=[(i,.1*(i-1),0.,0.,.1,0.,'STRAIGHT_FWD') for i in range(1,11)]
    metrics=calculate(gt,{'wheel_odom':odom})['wheel_odom']
    assert metrics['position_rmse_m']<1e-10
    assert metrics['heading_rmse_deg']<1e-10


def test_outlier_and_duplicate_stamps(tmp_path):
    fields=['stream','wall_time_s','sim_recv_s','stamp_s','x_m','y_m','yaw_rad','vx_mps','wz_rps','state']
    with (tmp_path/'samples.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
        for k in range(1,11):
            for stream,scale in [('ground_truth',1.),('wheel_odom',1.1)]:
                writer.writerow({'stream':stream,'wall_time_s':k/10,'sim_recv_s':k+.1,
                    'stamp_s':k,'x_m':k*.1*scale,'y_m':0,'yaw_rad':0,
                    'vx_mps':.1*scale,'wz_rps':0,'state':'STRAIGHT_FWD'})
    report=analyze(tmp_path,plots=False)
    assert report['accuracy']['wheel_odom']['position_rmse_m']>.03
    assert (tmp_path/'summary.json').exists()
    assert (tmp_path/'summary.csv').exists()

def test_read_streams_discards_nonfinite_measurement_fields(tmp_path):
    fields=['stream','wall_time_s','sim_recv_s','stamp_s','x_m','y_m','yaw_rad','vx_mps','wz_rps','state']
    source=tmp_path/'samples.csv'
    with source.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
        for index in range(1,8):
            for stream in ('ground_truth','ekf_odom'):
                writer.writerow({
                    'stream':stream,'wall_time_s':index/10,'sim_recv_s':index+.1,
                    'stamp_s':index,'x_m':index*.1,'y_m':0.0,'yaw_rad':0.0,
                    'vx_mps':.1,'wz_rps':0.0,'state':'STRAIGHT_FWD'
                })
        invalid_rows=[
            {'stamp_s':8,'x_m':'nan'},
            {'stamp_s':9,'y_m':'inf'},
            {'stamp_s':'nan','x_m':0.0},
            {'stamp_s':10,'yaw_rad':'-inf'},
            {'stamp_s':11,'vx_mps':'nan'},
            {'stamp_s':12,'wz_rps':'inf'},
        ]
        for bad in invalid_rows:
            row={
                'stream':'ground_truth','wall_time_s':1,'sim_recv_s':1,
                'stamp_s':13,'x_m':0,'y_m':0,'yaw_rad':0,
                'vx_mps':0,'wz_rps':0,'state':'STRAIGHT_FWD'
            }
            row.update(bad)
            writer.writerow(row)
    streams=read_streams(source)
    assert len(streams['ground_truth'])==7
    assert len(streams['ekf_odom'])==7
    assert all(math.isfinite(value) for row in streams['ground_truth'] for value in row[:6])

