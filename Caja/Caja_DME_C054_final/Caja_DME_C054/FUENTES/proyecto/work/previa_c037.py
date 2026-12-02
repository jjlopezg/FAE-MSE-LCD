from pathlib import Path
import json,math
out=Path('outputs/Caja_DME_C037_PREVIA');out.mkdir(exist_ok=True)
source=Path('work/previa_c036.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
source=source.replace('outputs/Caja_DME_C036_PREVIA','outputs/Caja_DME_C037_PREVIA/Origen_C036')
c={};exec(compile(source,'origen_C036','exec'),c)
globals().update({k:c[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','box','add','cyl','base','top','front','rear','plate','pump','arduino']})
# Four identical capsule slots, in two aligned transverse pairs around the motor.
xs=[88,114];ys=[70,103];holes=[]
for y in ys:
 for x in xs:
  profile=m.CrossSection.hull_points([[x+1.5*math.cos(t),yy+1.5*math.sin(t)] for yy in [y-1.5,y+1.5] for t in np.linspace(0,2*math.pi,96,endpoint=False)])
  holes.append(profile.extrude(5).translate((0,0,19)))
new_plate=plate
for hole in holes:new_plate=new_plate-hole
assert len(new_plate.decompose())==1
assert mesh(new_plate).is_watertight and mesh(new_plate).is_winding_consistent
for opening in holes:
 assert abs((new_plate^opening).volume())<1e-5
 # At least2.5mm of continuous plate to the outer edge around each3x6 slot.
 outer_section=opening.slice(21).offset(2.5).extrude(.1).translate((0,0,21))
 assert abs((outer_section-plate).volume())<1e-4
# Illustrative two3.6mm wide ties, following tangents around the approximate motor.
def tie(y):
 cx,cz,r=99,45,17.6
 pts=[[88,19],[88,23]]
 a=math.atan2(23-cz,88-cx)-math.acos(r/math.hypot(88-cx,23-cz))
 b=math.atan2(23-cz,114-cx)+math.acos(r/math.hypot(114-cx,23-cz))
 if a<0:a+=2*math.pi
 if b>math.pi:b-=2*math.pi
 pts += [[cx+r*math.cos(t),cz+r*math.sin(t)] for t in np.linspace(a,b,128)]
 pts += [[114,23],[114,19]]
 if sum(a[0]*b[1]-b[0]*a[1] for a,b in zip(pts,pts[1:]+pts[:1]))<0:pts.reverse()
 section=m.CrossSection([pts])
 strap=section.offset(.4)-section.offset(-.4)
 return strap.extrude(3.6).rotate((90,0,0)).translate((0,y+1.8,0))
ties=[tie(y) for y in ys]
assert all(t.volume()>100 for t in ties)
for strap in ties:
 for name,other in [('plataforma',new_plate),('bomba',pump),('base',base),('tapa',top),('frontal',front),('trasera',rear),('Arduino',arduino)]:
  v=abs((strap^other).volume());assert v<1e-4,('brida',name,v)
for dx,dy,dz in [(0,0,-1),(0,0,1),(-.5,0,0),(.5,0,0),(0,-.5,0),(0,.5,0)]:
 moving=add([new_plate,pump]+ties).translate((dx,dy,dz))
 for other in [base,top,front,rear,arduino]:assert abs((moving^other).volume())<1e-4
report=dict(revision='C037 PREVIA',base_caja='C036',pasos_brida=[dict(x=x,y=y,longitud=6,ancho=3) for y in ys for x in xs],cantidad_bridas=2,ancho_brida_ilustrada=3.6,ancho_brida_maximo_propuesto=4.8,borde_minimo_modelado=2.5,anclajes_bomba_originales='Ranuras X64/X84,Y51 conservadas',separacion_columnas=26,separacion_filas=33,orientacion='Dos parejas transversales paralelas a la linea entre anclajes de bomba',orejas_y_suspension='Sin cambios',plataforma_cerrada=True,movimiento_con_bridas_muestreado=True,STL_generados=False,medidas_motor_fisico_pendientes=True)
(out/'Pasos_bridas_C037.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1170),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1170,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
blue=np.array([72,144,197]);gold=np.array([219,169,78]);gray=np.array([105,115,126])
render([(mesh(new_plate),blue),(mesh(pump),gray)]+[(mesh(t),gold) for t in ties],[1,-1.3,1.8],np.array([75,68,36]),5.0,590,600,[10,180,1160,995])
render([(mesh(new_plate),blue)],[0,-.0001,1],np.array([75,68,20]),4.5,1515,585,[1190,190,1880,1010])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,25),'C037 | Cuatro pasos para dos bridas de sujecion del motor',font=b(35),fill=ink)
d.text((40,83),'Dos parejas alineadas, paralelas a los anclajes de la bomba. Orejas y suspension conservadas.',font=f(26),fill=muted)
d.text((40,155),'Bomba montada · bridas ilustrativas en dorado',font=b(25),fill=ink)
d.text((1210,155),'Plataforma sin bomba · vista superior',font=b(24),fill=ink)
d.line([(1175,150),(1175,1010)],fill='#d2dbe3',width=2)
for y in ys:
 for x in xs:
  px=1515+(x-75)*4.5;py=585-(y-68)*4.5
  d.ellipse((px-15,py-22,px+15,py+22),outline='#c78c2e',width=3)
d.text((40,1040),'Pasos de6 x3 mm:adecuados como propuesta para bridas de hasta4,8 mm de ancho.',font=f(25),fill=muted)
d.text((40,1080),'Comprobados2,5 mm de borde y paso de bridas en el modelo. Bomba real y apriete pendientes de prueba.',font=f(24),fill='#2e7955')
d.text((40,1125),'Solo imagen previa; sin STL nuevos. La brida se fija a la plataforma flotante, no a la caja.',font=f(24),fill=muted)
im.save(out/'Previa_C037.png')
print((out/'Previa_C037.png').resolve());print(json.dumps(report,ensure_ascii=False,indent=2))
