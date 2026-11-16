import yaml, sys, json
base=yaml.safe_load(open('/home/sid2404/ece484/car_data/sid/slam_car.yaml'))
p=base['slam_toolbox']['ros__parameters']
p.update(json.loads(sys.argv[2])); p['use_sim_time']=True; p['enable_interactive_mode']=False
yaml.safe_dump(base,open(sys.argv[1],'w'))
