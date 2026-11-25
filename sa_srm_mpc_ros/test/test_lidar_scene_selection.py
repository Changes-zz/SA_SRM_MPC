from sa_srm_mpc_ros.lidar_scene_policy import select_scene_obstacles


def test_topk_prefers_approach_and_flags_truncation():
    obs=[{'id':str(i),'mean':[x,0,v,0]} for i,(x,v) in enumerate([(1,-1),(-2,-.2),(-3,-.1),(-4,-.1),(-5,-.1)])]
    static=[[.1*i, 1., .2] for i in range(13)]
    dyn,st,truncated=select_scene_obstacles(obs,static,(0,0),(0,0),(1,0),6,4,12)
    assert truncated and len(dyn)==4 and dyn[0]['id']=='0' and len(st)==12


def test_outside_roi_flags_incomplete_selection():
    dyn,st,truncated=select_scene_obstacles([{'id':'outside','mean':[7,0,0,0]}],[],(0,0),(0,0),(1,0),6,4,12)
    assert truncated and dyn==[] and st==[]
