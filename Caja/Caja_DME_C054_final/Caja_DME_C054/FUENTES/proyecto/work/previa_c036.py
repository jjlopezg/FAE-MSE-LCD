from pathlib import Path
import json
out=Path('outputs/Caja_DME_C036_PREVIA');out.mkdir(exist_ok=True)
source=Path('work/previa_c035.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
source=source.replace('outputs/Caja_DME_C035_PREVIA','outputs/Caja_DME_C036_PREVIA/Origen_C035')
c={};exec(compile(source,'origen_C035','exec'),c)
globals().update({k:c[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','box','add','cyl','insert_pocket','plate','pump','arduino']})
rounded=c['ctx']['ctx']['rounded'];inner=c['inner'];H=75
# Keep the200mm total envelope, extend the body10mm at either end.
outer=rounded(143,H,6).extrude(180).rotate((90,0,0)).translate((0,170,0))
void=rounded(137,H-6,3).extrude(182).rotate((90,0,0)).translate((3,171,3))
shell=outer-void
low_shell=shell^box(-1,-11,0,145,182,22)
high_shell=shell^box(-1,-11,22,145,182,H-21)
end_regions=[box(-1,-10,-1,145,21,H+2),box(-1,150,-1,145,20,H+2)]
base=c['new_base']
for region in end_regions:base=base+(low_shell^region)
# Remove a5mm slice of the vertical walls/columns; keep screw receiver ends intact.
old_top=c['new_top']
top=add([old_top^box(-1,-11,20,145,182,30),(old_top^box(-1,-11,55,145,182,30)).translate((0,0,-5))])
for region in end_regions:top=top+(high_shell^region)
for x in [1.5,139.9]:base=base+box(x,1,20,1.6,158,5)
for x in [1.2,139.6]:top=top-box(x,.7,21,2.2,158.6,4.3)
# Restore holes removed by filling old end joints; the board/pump layout is unchanged.
for x,y in inner['closure']:
 base=base-cyl(3.4,24,x,y,-1)-m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0))
for x,y in inner['vent_centres']:base=base-inner['slot'](x,y,20,3.6)
for x,y in inner['mega_holes']:base=base-insert_pocket(x,y,11,False,False)
for x,y in inner['g']['axes']:base=base-insert_pocket(x,y,11,False)
frame_profile=rounded(136.4,H-6.6,2.7).translate((3.3,3.3))-rounded(133.2,H-9.8,1.1).translate((4.9,4.9))
shoulder_profile=m.CrossSection.square((143,H))-m.CrossSection.square((133.2,H-9.8)).translate((4.9,4.9))
def make_cap(is_front):
 if is_front:
  cap=rounded(143,H,6).extrude(9.7).rotate((90,0,0)).translate((0,-10.3,0))
  cap=cap-box(3,-17,3,137,8,H-6)
  frame=frame_profile.extrude(12).rotate((90,0,0))
  shoulder=shoulder_profile.extrude(1.7).rotate((90,0,0)).translate((0,-10.3,0))
 else:
  cap=rounded(143,H,6).extrude(9.7).rotate((90,0,0)).translate((0,180,0))
  cap=cap-box(3,169,3,137,8,H-6)
  frame=frame_profile.extrude(12).rotate((90,0,0)).translate((0,172,0))
  shoulder=shoulder_profile.extrude(1.7).rotate((90,0,0)).translate((0,172,0))
 return add([cap,frame,shoulder])
front=make_cap(True);rear=make_cap(False)
front_axes=[(10,-5),(133,-5)];rear_lower=[(74,165),(127,165)];rear_upper=[(16,165),(127,165)]
def receivers(cap,centres,upper,is_front):
 for x,y in centres:
  z0=H-12.3 if upper else 3
  if upper:z0=H-12.3
  arm_y=-12 if is_front else 165
  cap=add([cap,cyl(10,9.3,x,y,z0),box(x-5,arm_y,H-5.5 if upper else 3.3,10,7,2.2)])
  lo,hi=(-12,0) if is_front else(160,172)
  pts=[[lo,H-3.4],[hi,H-3.4],[y,H-12.3]] if upper else [[lo,3.4],[hi,3.4],[y,12.3]]
  for dx in [-3.5,1.1]:cap=cap+m.CrossSection.hull_points(pts).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0))
  cap=cap-insert_pocket(x,y,H-3 if upper else 3,not upper)
 return cap
front=receivers(receivers(front,front_axes,False,True),front_axes,True,True)
rear=receivers(receivers(rear,rear_lower,False,False),rear_upper,True,False)
# Shortened peripheral ribs next to each face, with both glass and rocker dimensions retained.
face_ribs=[]
for x in [22,46,71.5,97,121]:
 for pts in [[[-17.3,2.8],[-13,2.8],[-17.3,7.2]],[[-17.3,H-2.8],[-13,H-2.8],[-17.3,H-7.2]]]:
  face_ribs.append(m.CrossSection.hull_points(pts).extrude(2.4).rotate((90,0,90)).translate((x-1.2,0,0)))
for z in [18,37.5,57]:
 for pts in [[[2.8,-17.3],[9,-17.3],[2.8,-13]],[[140.2,-17.3],[134,-17.3],[140.2,-13]]]:
  face_ribs.append(m.CrossSection.hull_points(pts).extrude(2.4).translate((0,0,z-1.2)))
front=add([front]+face_ribs)
rear=add([rear]+[r.mirror((0,1,0)).translate((0,160,0)) for r in face_ribs])
glass=rounded(104.6,72.5,4.2).extrude(1.01).rotate((90,0,0)).translate((6.7,-19,1.25))
lcd=box(15.8,-21,7.3,88.4,21,60.4)
switch=box(118.15,-21,27.9,12.7,6,19.2)
front=front+box(113.75,-17.1,23.7,21.5,.6,27.6)
switch_rebate=rounded(15.5,21.6,.5).extrude(2.01).rotate((90,0,0)).translate((116.75,-18,26.7))
front=front-glass-lcd-switch-switch_rebate
def axis_y(d,h,y0,d_top=None):
 return m.Manifold.cylinder(h,d/2,(d if d_top is None else d_top)/2,circular_segments=96).rotate((-90,0,0)).translate((123,y0,13))
rear=rear-box(40.1,160,8.5,22,22,19)
rear=rear-cyl(12.4,8).rotate((-90,0,0)).translate((87.5,175,14.7))
for d,x,z in [(15,35.75,58),(1,107.25,58),(1,105.25,13)]:rear=rear-cyl(d,8).rotate((-90,0,0)).translate((x,175,z))
stub=axis_y(6,9,168)+axis_y(6.4,2,170,6)+axis_y(5.6,2.5,168,6.4)+axis_y(12,1,176.5)
rear=(rear+stub)-axis_y(4,14,167)
# The new symmetric front bosses approach the rounded inside corners.
# Relieve only their hidden outer tips against the exact body shell profile.
front=front-shell
for x,y in front_axes+rear_lower:
 base=base-cyl(3.4,5,x,y,-1)-m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0))
for x,y in front_axes+rear_upper:
 top=top-cyl(3.4,5,x,y,H-3.2)-m.Manifold.cylinder(1.5,1.7,3.2,circular_segments=96).translate((x,y,H-1.5))
parts={'base':base,'tapa':top,'frontal':front,'trasera':rear,'plataforma':plate,'bomba':pump,'Arduino':arduino}
checks={}
for i,a in enumerate(parts):
 for bb in list(parts)[i+1:]:
  vol=abs((parts[a]^parts[bb]).volume());checks[a+'/'+bb]=vol;assert vol<1e-4,(a,bb,vol)
for name in ['base','tapa','frontal','trasera']:
 assert len(parts[name].decompose())==1,(name,len(parts[name].decompose()))
 ob=mesh(parts[name]);assert ob.is_watertight and ob.is_winding_consistent,name
for distance in [i/2 for i in range(81)]:
 for cap,direction in [(front,-1),(rear,1)]:
  moving=cap.translate((0,direction*distance,0))
  for other in [base,top,plate,pump,arduino]:assert abs((moving^other).volume())<1e-4,('insercion',direction,distance)
for dx,dy,dz in [(0,0,-1),(0,0,1),(-.5,0,0),(.5,0,0),(0,-.5,0),(0,.5,0)]:
 moving=(plate+pump).translate((dx,dy,dz))
 for other in [base,top,front,rear,arduino]:assert abs((moving^other).volume())<1e-4,('suspension',dx,dy,dz)
for other in [base,top,pump,plate,arduino,rear]:assert abs((lcd^other).volume())<1e-4,('LCD',)
assert abs((lcd^front).volume())<1e-4
seat_probes=[]
for solid,centres,entry,up in [(base,inner['mega_holes'],11,False),(base,inner['g']['axes'],11,False),(top,inner['closure'],20.3,True),(front,front_axes,3,True),(front,front_axes,H-3,False),(rear,rear_lower,3,True),(rear,rear_upper,H-3,False)]:
 for x,y in centres:
  v=abs((solid^cyl(4.38,4.98,x,y,entry+.01 if up else entry-4.99)).volume());assert v<1e-5
  seat_probes.append(dict(x=x,y=y,entrada_z=entry,interferencia=v))
assert len(seat_probes)==22
report=dict(revision='C036 PREVIA',exterior=[143,200,75],reparto=[10,180,10],solape=10,frontal_tetones=front_axes,trasera_tetones_inferiores=rear_lower,trasera_tetones_superiores=rear_upper,cristal_rebaje=[104.6,72.5,1],cristal_margen_vertical=1.25,LCD_centro_z=37.5,bomba_techo_minimo_conservador=2,bomba_techo_movimiento_z1_minimo_conservador=1,intersecciones_mm3=checks,movimiento_muestreado=True,ensamblaje_extremos_verificado=True,STL_generados=False,prueba_fisica=False)
report.update(alojamientos_sondeados=seat_probes)
(out/'Revision_C036.json').write_text(json.dumps(report,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1210),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1210,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
colors={'base':[178,191,204],'frontal':[134,178,211],'trasera':[152,192,168],'bomba':[94,104,115],'plataforma':[53,135,196],'Arduino':[53,145,101]}
render([(mesh(parts[k]),np.array(col)) for k,col in colors.items()],[1,-1.3,2],np.array([71.5,80,22]),4.2,600,600,[10,190,1200,1030])
render([(mesh(front),np.array(colors['frontal']))],[0,-1,.03],np.array([71.5,-20,37.5]),4.4,1535,410,[1230,230,1880,700])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,30),'C036 | Ambos extremos10 mm · altura total75 mm',font=b(37),fill=ink)
d.text((40,90),'Se conserva el fondo total200 mm:10 frontal +180 cuerpo +10 trasera. Ancho143 mm.',font=f(26),fill=muted)
d.text((40,160),'Conjunto abierto · bomba y Arduino conservan su posicion',font=b(24),fill=ink)
d.text((1240,160),'Frontal · cristal y ventana conservados',font=b(24),fill=ink)
d.line([(1215,160),(1215,1040)],fill='#d1dbe3',width=2)
for label,y in [('Frontal y trasera:10 mm visibles',755),('20 mm de profundidad con solape.',795),('Tetones delanteros recolocados',855),('para no invadir el modulo LCD.',895),('Cristal:1,25 mm de margen vertical.',955)]:d.text((1250,y),label,font=f(24),fill=muted)
d.text((40,1070),'Comprobados encajes y movimiento muestreado. Bomba:solo2 mm conservadores bajo nervios,1 mm al subir1 mm.',font=f(25),fill='#945a2e')
d.text((40,1120),'El margen requiere medir la bomba real antes de imprimir. Menor fondo del panel no garantiza eliminar el arqueo.',font=f(24),fill=muted)
d.text((40,1170),'Solo imagen previa; no se generan STL nuevos.',font=f(23),fill=muted)
im.save(out/'Previa_C036.png')
print((out/'Previa_C036.png').resolve());print(json.dumps(report,indent=2))

