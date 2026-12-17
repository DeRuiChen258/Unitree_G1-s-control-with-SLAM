"""Independent simulator-side Task 04 scenarios. No metadata for the actor."""
PROFILES = ('uneven', 'slope', 'rubble', 'random_steps', 'narrow', 'low_obstacles', 'spaced_pillars')


def build(profile, rng, cursor, width, box, cylinder):
    if profile not in PROFILES:
        raise ValueError('Unknown Task04 terrain profile')

    def patch(name, x, y, length, breadth, height, delta=0.):
        box(name, (x+length/2, y, height/2+.001), (length,breadth,height),
            texture=True, top_delta=delta)

    if profile == 'slope':
        length = float(rng.uniform(.9,1.25))
        rise = float(rng.uniform(.07,.13))
        for i,delta in enumerate([rise,-rise]):
            patch(f'terrain_slope_{i}',cursor,0.,length,width,.006+rise/2,delta)
            cursor += length
    elif profile == 'rubble':
        # Separate fixed stones. Keep the underlying floor and visible gaps.
        for i in range(5):
            for j in range(-2,3):
                length=float(rng.uniform(.21,.275))
                breadth=float(rng.uniform(.18,.23))
                height=float(rng.uniform(.015,.075))
                patch(f'terrain_stone_{i}_{j+2}',cursor+.5*(.30-length),
                      j*.26+float(rng.uniform(-.01,.01)),length,breadth,height)
            cursor += .30
    elif profile == 'random_steps':
        height=0.
        for i in range(6):
            length=float(rng.uniform(.32,.46))
            height+=float(rng.uniform(.045,.10)) if i<3 else -height/(7-i)
            patch(f'terrain_step_{i}',cursor,0.,length,width,height)
            cursor+=length
    elif profile == 'narrow':
        length=float(rng.uniform(1.5,2.3))
        gap=float(rng.uniform(1.08,1.30))
        for i,side in enumerate([-1,1]):
            box(f'PassageWall{i}',(cursor+length/2,side*(gap+.12)/2,.801),(length,.12,1.6))
        cursor+=length
    elif profile == 'low_obstacles':
        for i in range(3):
            length=float(rng.uniform(.08,.14))
            patch(f'terrain_low_{i}',cursor,0.,length,width,float(rng.uniform(.03,.09)))
            cursor+=length+float(rng.uniform(.48,.65))
    elif profile == 'spaced_pillars':
        for i in range(3):
            radius=float(rng.uniform(.14,.24))
            height=float(rng.uniform(1.10,1.45))
            cylinder(f'Pillar{i}',(cursor+.65,float(rng.uniform(-.55,.55)),.001+height/2),radius,height)
            cursor+=float(rng.uniform(1.15,1.65))
    else:
        for i in range(5):
            length=float(rng.uniform(.28,.36))
            height=float(rng.uniform(.035,.10))
            patch(f'terrain_patch_{i}',cursor,float(rng.uniform(-.03,.03)),length,width,height)
            cursor+=length
    return cursor+.4

