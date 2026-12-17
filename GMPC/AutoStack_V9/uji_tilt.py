"""Cek posisi, tombol, dan pembatalan saat sensor terganggu."""
from uji_misi import Sim
import robot_bbox_fixed as r

if __name__=='__main__':
    zone=r.photo_zone('merah')
    for box,expected in [([139,179,46,38],True),([92,179,46,38],False),
                         ([139,143,46,38],False),([154,191,16,14],False),([122,179,80,38],False),([141,181,41,33],True),([139,192,46,38],False)]:
        assert r.in_pickup_zone(r.pickup_metrics({'bbox':box},320,240,zone),zone)==expected
    keys=Sim('keys').run()
    assert keys.events==list('NMTF') and keys.cam==1500 and keys.door==500
    assert Sim('swap').run().events==list('NMFT')
    print('Lulus tombol N buka, M tutup, T turun, F naik dan zona foto')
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
