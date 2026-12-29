from pathlib import Path
import re, json, csv, sys, hashlib, zipfile
w=Path(__file__).resolve().parent
root=w.parent
files={}
for path in [root/'Core/Src/freertos.c',*sorted(root.glob('source/task/Chassis_Task/*.[ch]')),*[root/'source'/f for f in ['task/imuTempCtrl.c','task/Remoter.c','task/IMU_Task/IMU_Task.c','module/IMU/IMUtool.c','module/Dbus/DBusSys.c','module/Dbus/DBusSys.h','module/control/KinematicSolution/OmniAMecanum/omni_mecanum_kinematics.c','module/control/KinematicSolution/OmniAMecanum/omni_mecanum_kinematics.h']]]:
    files[path.name]=[path.relative_to(root).as_posix(),path.read_text(encoding='utf-8-sig').splitlines()]
def val(file,key):
    line=next(l for l in files[file][1] if re.match(r'#define\s+'+key+r'\s',l))
    v=line.split()[2].strip('()').rstrip('U')
    return v if v.startswith('0x') else float(v.rstrip('f'))
cfg='chassis_config.h'
rise='rising_config.h'
nums=[val(cfg,'CHASSIS_'+key) for key in 'WHEEL_MAX_LINEAR_SPEED_MPS WHEEL_SPEED_TO_MPS WHEEL_MAX_ROTATION_RAW RC_MAX_VALUE HEADING_KP HEADING_KD HEADING_MAX_OUTPUT HEADING_TIMEOUT_MS TASK_PERIOD_MS WHEEL_SPEED_PID_KP WHEEL_SPEED_PID_MAX_OUT'.split()]
ids=[val(cfg,'CHASSIS_WHEEL_FEEDBACK_ID_'+n) for n in ['LF','LR','RR','RF']]+[val(rise,'Rising_Motor_3508_'+n+'_id') for n in ['Left','Right']]
ids+=[val(rise,'DM_l0010l_Master_ID_'+n) for n in ['Left','Right']]
tx=[val(cfg,'CHASSIS_WHEEL_CONTROL_ID')]*4+[val(rise,'Rising_Motor_ALL_id')]*2+[val(rise,'DM_l0010l_CAN_ID_'+n) for n in ['Left','Right']]
for i in [0,1]:
    line=next(l for l in files['IMU_Task.c'][1] if ('device.imu_msg.can_msg.id =' if i else 'device.can_cfg.id =') in l)
    (ids if i else tx).append(re.search('0x[0-9A-Fa-f]+',line)[0])
nums.extend([val('DBusSys.h','DBUS_TIMEOUT_MS'),val(rise,'RISING_FEEDBACK_TIMEOUT_MS'),val('IMUtool.c','IMU_BIAS_SAMPLES'),val(rise,'Rising_DM_Normal_Target_Angle'),val(rise,'Rising_DM_Dbus_Down_Target_Angle'),val(rise,'RISING_TRACK_FULL_INPUT'),val(rise,'Max_Rising_Motor_Velocity'),val('omni_mecanum_kinematics.h','CHASSIS_WZ_SET_SCALE')])
log=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else w/'replay.csv'
rows=[]
if log.is_file():
    with log.open(encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            rows.append({k:float(row[k]) for k in 'ms sw2 ch1 ch2 ch3 yaw LF LFv LR LRv RR RRv RF RFv'.split()})
if len(rows)<2 or rows[0]['ms']>=rows[-1]['ms']:rows=[]
digest=hashlib.sha256(json.dumps(files).encode()).hexdigest()
stamp=w/'review.sha256'
if not stamp.exists():stamp.write_text(digest)
data=dict(files=files,nums=nums,ids=ids,tx=tx,rows=rows,log=log.name,changed=stamp.read_text()!=digest,branch='RM 27 · 底盘',head='源码摘要 '+digest[:10],dirty=False,date='离线工作台')
out=(w/'view.html').read_text(encoding='utf-8-sig').replace('/*DATA*/',json.dumps(data,ensure_ascii=False,allow_nan=False).replace('<',r'\u003c'))
(w/'index.html').write_bytes(out.encode('utf8'))
# Keep the archive reproducible and include only the self-contained offline page.
with zipfile.ZipFile(w/'chassis-workbench.zip','w') as z:
    z.writestr(zipfile.ZipInfo('workbench/index.html'),out.encode('utf8'),compress_type=zipfile.ZIP_DEFLATED)
print(len(files),'source files,',len(rows),'samples',nums,ids,tx)
