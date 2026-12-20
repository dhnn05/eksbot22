"""Cek posisi, tombol, dan pembatalan saat sensor terganggu."""
from uji_misi import Sim
import robot_bbox_fixed as r

if __name__=='__main__':
    zone=r.photo_zone('merah')
    import numpy as np
    mask=np.zeros((240,320),dtype=np.uint8)
    mask[100:150,120:200]=255
    assert not r.zone_hit(mask,zone)
    mask[200,160]=255
    assert not r.zone_hit(mask,zone)
    mask[180:186,140:146]=255
    assert r.zone_hit(mask,zone)
    f=np.zeros((240,320,3),np.uint8)
    f[180:210,145:180]=(255,0,0)
    assert not r.zone_hit(r.process_frame(f,r.DEFAULT_HSV['merah'])[1],zone)
    keys=Sim('keys').run()
    assert keys.events==list('NMFT') and keys.cam==1550 and keys.door==2333
    assert Sim('swap').run().events==list('NMTF')
    print('Lulus tombol N buka, M tutup, T naik, F turun dan zona foto')
    for case in ['jam','off','video_loss','tilt_loss']:
        a=Sim(case).run()
        assert not a.picks
        if case in ('video_loss','tilt_loss'):
            assert len(a.durations)==1 and .28<=a.durations[0]<.4
        else: assert not a.durations
        print('Lulus',case,'tanpa pickup')
    a=Sim('manual_pick').run()
    assert len(a.picks)==1 and a.cam==2000 and a.moves==list('T'*10)
    print('Lulus E manual tanpa menaikkan kamera')
