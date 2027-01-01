"""Generate the README's figures from the same ideal model."""
from pathlib import Path
from math import cos,sin,radians
from verify import R,R_EARTH,DV,evaluate
DIR=Path(__file__).resolve().parent.parent/'assets'
def figure(name,burn=None):
    cx,cy,s=260,230,.028
    def p(r,a):
        a=radians(a)
        return cx+s*r*cos(a),cy-s*r*sin(a)
    def marker(r,a,color):
        x,y=p(r,a)
        return f'<circle cx="{x:.2f}" cy="{y:.2f}" r="6" fill="{color}" stroke="#101012" stroke-width="2"/>'
    def label(x,y,t,color="#d9d9dd",size=17):
        return f'<text x="{x}" y="{y}" fill="{color}" font-family="monospace" font-size="{size}">{t}</text>'
    g=['<svg xmlns="http://www.w3.org/2000/svg" width="880" height="460" viewBox="0 0 880 460" role="img">','<rect width="880" height="460" rx="7" fill="#101012"/>',
       f'<circle cx="{cx}" cy="{cy}" r="{R_EARTH*s}" fill="#262a30" stroke="#565a60"/>',
       f'<circle cx="{cx}" cy="{cy}" r="{R*s}" fill="none" stroke="#9a9ca1" stroke-width="2"/>',
       label(226,235,"EARTH","#999da4",14),f'<path d="M{cx-210} {cy}h420 M{cx} {cy-210}v420" stroke="#44474d" stroke-dasharray="3 8"/>']
    if burn is None:
        g += [marker(R,0,"#ec6c83"),marker(R,30,"#88d7e1"),label(510,80,"CATCH THE SATELLITE","#ec6c83",24),label(510,135,"Target leads by 30°"),label(510,169,"Circular orbit: r = 7,000 km"),label(510,203,"Three chaser revolutions"),label(510,260,"●  Chaser at t = 0","#ec6c83"),label(510,292,"●  Target at t = 0","#88d7e1"),label(510,358,"Choose your first burn below.","#d9d9dd",16)]
        x1,y1=p(1000,0); x2,y2=p(1000,30)
        g += [f'<path d="M{x1} {y1} A28 28 0 0 0 {x2} {y2}" fill="none" stroke="#eee"/>', label(289,211,"30°","#ddd",13)]
    else:
        d=evaluate(burn); a=d['a']; other=2*a-R
        import math
        g += [f'<ellipse cx="{cx+s*(R-other)/2:.3f}" cy="{cy}" rx="{a*s:.3f}" ry="{math.sqrt(R*other)*s:.3f}" fill="none" stroke="#ec6c83" stroke-width="2" stroke-dasharray="5 4"/>',
              marker(R,d['angle'],"#88d7e1"),marker(R,0,"#ec6c83")]
        if abs(d['angle'])<1e-6:
            x,y=p(R,0);g.append(f'<circle cx="{x}" cy="{y}" r="11" stroke="#88d7e1" stroke-width="2" fill="none"/>')
        g += [label(510,80,name.upper(),"#ec6c83",24),label(510,134,f"Time: {d['t']/3600:.3f} h"),label(510,169,f"Phase error: {abs(d['angle']):.2f}°"),label(510,204,f"Miss distance: {d['miss']:.1f} km"),label(510,240,f"Minimum altitude: {d['min_altitude']:.1f} km"),label(510,295,"●  Chaser at return","#ec6c83"),label(510,326,"●  Target at return","#88d7e1"),label(510,380,"Ideal two-body calculation","#999da4",15)]
    g.append('</svg>')
    (DIR/f'rendezvous-{name.lower()}.svg').write_text('\n'.join(g))
if __name__=='__main__':
    figure('start')
    for name,burn in [('retrograde',-DV),('prograde',DV),('coast',0)]: figure(name,burn)
