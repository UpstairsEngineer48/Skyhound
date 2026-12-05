#!/usr/bin/env python3
"""Applies the Gazebo-side hexapod tuning to this workspace (idempotent, edits files in place).

    python3 tools/apply_hexa_tuning.py                 # run from the workspace root, or give the workspace path as argv[1]
    VEL_LIMIT=5 EFF_LIMIT=20 IMU_RATE=100 POLICY_DIR=~ python3 tools/apply_hexa_tuning.py

What it changes (see HEXAPOD_TUNING_CHANGES.md for the why):
  1. hexa_description/urdf/{hexapod.urdf.xacro,hexapod_rl.urdf.xacro,hexapod.urdf}: every <limit> gets velocity=VEL_LIMIT, effort=EFF_LIMIT
  2. hexa_description/urdf/*.xacro: IMU sensor update_rate -> IMU_RATE
  3. hexa_description/config/controller.yaml: comment that the plugin gain cannot be set from yaml
  4. skyhound_sim/launch/sim.launch.py: IGN_GAZEBO_SYSTEM_PLUGIN_PATH puts the patched gz_ros2_control first
  5. hexapod_control/policies/: copies hexa_policy.npz + hexa_policy.json from POLICY_DIR (default ~, then ~/Downloads)
The plugin gain (0.5) is a separate step: bash tools/setup_patched_plugin.sh
"""
import os,re,shutil,sys
ws=os.path.abspath(sys.argv[1]) if len(sys.argv)>1 else os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)),'..'))
vel=os.environ.get('VEL_LIMIT','5')
eff=os.environ.get('EFF_LIMIT','20')
imu=os.environ.get('IMU_RATE','100')
src=os.path.join(ws,'src')
des=os.path.join(src,'hexa_description')
assert os.path.isdir(des),'not a Skyhound workspace: '+ws
def rd(p):return open(p,errors='ignore').read()
def wr(p,t):open(p,'w').write(t)
def rel(p):return os.path.relpath(p,ws)
def edit(p,rx,fn,tag):
    t=rd(p)
    new,n=rx.subn(fn,t)
    if new!=t:
        wr(p,new)
        print('  changed  %s: %s (%d place(s))'%(rel(p),tag,n))
    else:print('  already  %s: %s'%(rel(p),tag))
    return n
lim_v=re.compile(r'(<limit\b[^>]*\bvelocity=")[0-9.]+(")')
lim_e=re.compile(r'(<limit\b[^>]*\beffort=")[0-9.]+(")')
sens=re.compile(r'<sensor\b.*?</sensor>',re.S|re.I)
rate=re.compile(r'(<update_rate>\s*)[0-9.]+(\s*</update_rate>)')
def fix_imu(m):
    b=m.group(0)
    return rate.sub(lambda r:r.group(1)+imu+r.group(2),b,count=1) if re.search(r'imu',b[:b.find('>')+1],re.I) else b
print('1) joint limits: velocity=%s rad/s, effort=%s Nm'%(vel,eff))
for f in('hexapod.urdf.xacro','hexapod_rl.urdf.xacro','hexapod.urdf'):
    p=os.path.join(des,'urdf',f)
    if not os.path.isfile(p):print('  missing',rel(p));continue
    n=len(re.findall(r'<limit\b',rd(p)))
    if n!=18:print('  WARNING  %s has %d <limit> tags (expected 18)'%(rel(p),n))
    edit(p,lim_v,lambda m:m.group(1)+vel+m.group(2),'velocity')
    edit(p,lim_e,lambda m:m.group(1)+eff+m.group(2),'effort')
print('2) IMU update_rate -> %s Hz'%imu)
for f in('hexapod.urdf.xacro','hexapod_rl.urdf.xacro'):
    p=os.path.join(des,'urdf',f)
    edit(p,sens,fix_imu,'imu sensor') if os.path.isfile(p) else None
print('3) controller.yaml note')
p=os.path.join(des,'config','controller.yaml')
mk='# NOTE (tuning)'
if os.path.isfile(p) and mk not in rd(p):
    wr(p,mk+': position_proportional_gain can NOT be set here (plugin 0.7.21 reads it before this file is loaded).\n'+mk+': the gain is patched into a source build of gz_ros2_control, see tools/setup_patched_plugin.sh\n'+rd(p))
    print('  changed  '+rel(p))
else:print('  already  '+rel(p))
print('4) sim.launch.py: patched plugin first on IGN_GAZEBO_SYSTEM_PLUGIN_PATH')
p=os.path.join(src,'skyhound_sim','launch','sim.launch.py')
t=rd(p)
a="    env={'IGN_GAZEBO_RESOURCE_PATH':res,'IGN_GAZEBO_PLUGIN_PATH':plg}\n"
if 'IGN_GAZEBO_SYSTEM_PLUGIN_PATH' in t:print('  already  '+rel(p))
else:
    assert t.count(a)==1,'unexpected sim.launch.py'
    b=("    sp=os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','')\n"
       "    try:   # patched gz_ros2_control (gain 0.5, tools/setup_patched_plugin.sh): its lib dir goes FIRST so it beats the apt plugin\n"
       "        sp=get_package_prefix('gz_ros2_control')+'/lib'+(':'+sp if sp else '')\n"
       "    except PackageNotFoundError:\n"
       "        pass\n"
       "    env={'IGN_GAZEBO_RESOURCE_PATH':res,'IGN_GAZEBO_PLUGIN_PATH':plg,'IGN_GAZEBO_SYSTEM_PLUGIN_PATH':sp}\n")
    wr(p,t.replace(a,b));print('  changed  '+rel(p))
print('5) RL policy files -> src/hexapod_control/policies/')
dst=os.path.join(src,'hexapod_control','policies')
os.makedirs(dst,exist_ok=True)
cands=[os.environ.get('POLICY_DIR',''),os.path.expanduser('~'),os.path.expanduser('~/Downloads')]
for d in [os.path.expanduser(c) for c in cands if c]:
    if all(os.path.isfile(os.path.join(d,'hexa_policy'+e)) for e in('.npz','.json')):
        for e in('.npz','.json'):shutil.copy2(os.path.join(d,'hexa_policy'+e),os.path.join(dst,'hexa_policy'+e))
        print('  copied   hexa_policy.npz + .json from '+d);break
else:print('  WARNING  hexa_policy.npz/.json not found in %s; copy them to %s by hand'%(cands,rel(dst)))
print('done. Next: bash tools/setup_patched_plugin.sh   (needs github.com), then colcon build.')
