from robot_bbox_fixed import ApproachPD, decide, photo_zone

pd=ApproachPD()
assert pd.correction(.08,1,200)==40
u=pd.correction(.06,1.1,200)
assert 0<u<30 and pd.correction(.06,1.1,200)==u
assert pd.correction(.08,1.2,200)>40
assert pd.correction(-.08,2,200)==-40
assert pd.correction(0,2.1,200)==0
assert ApproachPD(kd=0).correction(.08,1,200)==40
zone=photo_zone('merah')
def run(x,t):
    return decide({'bbox':(x-10,50,21,21)},320,240,zone,178,140,3,pd,t)
l,r,msg=run(185,3)
assert l>r>0 and msg=='APPROACH PD'
assert run(270,3.1)[:2]==(140,-140) and pd.stamp is None
l,r,_=run(140,3.2)
assert r>l>0
assert decide(None,320,240,zone,178,140,0,pd,3.3)[:2]==(0,0) and pd.stamp is None
print('Lulus PD arah roda, redaman, frame berulang, reset dan target hilang')
