from pathlib import Path
import sys,json,math
sys.path.insert(0,str(Path('work/cad_libs').resolve()))
import manifold3d as m
import trimesh,numpy as np
from PIL import Image,ImageDraw,ImageFont
OUT=Path('outputs/Caja_DME_C029_PREVIA');OUT.mkdir(exist_ok=True)
source=Path('work/genera_paquete_c027.py').read_text(encoding='utf8').split('# Final receiving parts.')[0]
source=source.replace("OUT=Path('outputs/Caja_DME_C027')","OUT=Path('outputs/Caja_DME_C029_PREVIA/Referencia_origen')")
source=source.replace('OUT.mkdir(parents=True,exist_ok=True)','OUT.mkdir(parents=True,exist_ok=True)')
g={};exec(compile(source,'origen_C027','exec'),g)
rounded,cyl,insert_pocket,mesh,slot=[g[k] for k in ['rounded','cyl','insert_pocket','mesh','slot']]
def box(x,y,z,dx,dy,dz):return m.Manifold.cube((dx,dy,dz)).translate((x,y,z))
def add(solids):return m.Manifold.batch_boolean(solids,m.OpType.Add)
def sub(s,cuts):return m.Manifold.batch_boolean([s]+cuts,m.OpType.Subtract)
def extr_y(profile,y0,length):return profile.extrude(length).rotate((-90,0,0)).translate((0,y0,80))
# All parts: front Y-20..0, body0..160, rear160..180. Total200.
ext_profile=rounded(143,80,6)
ext=ext_profile.extrude(160).rotate((90,0,0)).translate((0,160,0))
inside=rounded(137,74,3).extrude(162).rotate((90,0,0)).translate((3,161,3))
shell=ext-inside
base=shell^box(-1,-1,0,145,162,22)
top=shell^box(-1,-1,22,145,162,59)
# Side locating rim, open at both ends for the removable caps.
rim=[box(x,11,20,1.6,138,5) for x in [1.5,139.9]]
base=add([base]+rim)
top=sub(top,[box(x,10.7,21,2.2,138.6,4.3) for x in [1.2,139.6]])
closure=[(10,32),(133,32),(7.5,142),(133,142)]
triangle=m.CrossSection.hull_points([[0,0],[12,0],[0,12]]).extrude(2.4).rotate((90,0,0))
for x,y in closure:
 diameter=8.5 if x==7.5 else 10
 webx=3 if x<74 else 131
 post=cyl(diameter,19,x,y)+box(webx,y-1.2,3,9,2.4,9)
 for xx in [x-1.2,x+1.2]:
  post=post+triangle.rotate((0,0,90 if y==32 else -90)).translate((xx,y+3.5 if y==32 else y-3.5,2.8))
 base=base+post
 column=cyl(diameter,56.7,x,y,20.3)
 left=2.5 if x<74 else x
 column=column+box(left,y-1.2,25.4,x-2.5 if x<74 else 140.5-x,2.4,51.6)
 top=top+column
 top=top-insert_pocket(x,y,20.3,True)
 base=base-cyl(3.4,24,x,y,-1)-m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0))
# Arduino moves8mm forward with every hole and component reference.
board_delta=-8
mega_holes=[(x,y+board_delta) for x,y in g['mega_holes']]
arduino=g['mega_reference'].translate((0,board_delta,0))
usb=g['usb_ref'].translate((0,board_delta,0))
pcb=g['pcb'].translate((0,board_delta,0))
base=add([base]+[cyl(8.5,8,x,y,3) for x,y in mega_holes])
base=sub(base,[insert_pocket(x,y,11,False,False) for x,y in mega_holes])
# Robust spring posts and platform retain their approved geometry/position.
base=add([base]+g['mounts'])
base=sub(base,[insert_pocket(x,y,11,False) for x,y in g['axes']])
plate=g['plate'];pump=g['pump']
floor_ribs=[box(x,22,3,2,116,3) for x in [33,102]]+[box(15,y,3,113,2,3) for y in [79,121]]
base=add([base]+floor_ribs)
vent_centres=[(x,144) for x in [88,98,108,118]]
vent_cuts=[slot(x,y,20,3.6) for x,y in vent_centres]
base=sub(base,vent_cuts)
# Shorten only the straight wall region of the approved frontal by20mm.
front=add([(g['front_new']^box(-1,-45,-1,145,20,82)).translate((0,20,0)),g['front_new']^box(-1,-5,-1,145,17,82)])
# Original frontal tongue, bottom rebate and screw pads are retained.
base=sub(base,[box(x,0,5,1.7,10.3,10.3) for x in [1.8,139.5]]+[box(4,0,1.5,135,10.3,1.6),box(3,0,3,137,10.3,2.2)])
front_axes=[(16,5),(127,5)]
for x,y in front_axes:base=base+cyl(10,3,x,y)
# Rear boot shell with a complete outer face and an interior locating frame.
rear=rounded(143,80,6).extrude(19.7).rotate((90,0,0)).translate((0,180,0))
rear=rear-box(3,159,3,137,18,74)
frame_profile=rounded(136.4,73.4,2.7).translate((3.3,3.3))-rounded(133.2,70.2,1.1).translate((4.9,4.9))
frame=frame_profile.extrude(12).rotate((90,0,0)).translate((0,162,0))
shoulder_profile=m.CrossSection.square((143,80))-m.CrossSection.square((133.2,70.2)).translate((4.9,4.9))
shoulder=shoulder_profile.extrude(1.7).rotate((90,0,0)).translate((0,162,0))
rear=add([rear,frame,shoulder])
# Local openings in the lower locating lip clear the two rear PCB stand-offs.
# They open toward the insertion edge; the main cap floor and rear shoulder stay whole.
for x,y in mega_holes:
 if y>145:rear=rear-box(x-4.65,149.5,3.05,9.3,9,2.15)
# Rear bosses avoid the PCB on the left; four M3 receivers, same bought insert.
rear_axes=[(74,155),(127,155)]
for x,y in rear_axes:
 rear=add([rear,cyl(10,9.3,x,y,3),cyl(10,9.3,x,y,67.7),box(x-5,155,3.3,10,7,2.2),box(x-5,155,74.5,10,7,2.2)])
 for dx in [-3.5,1.1]:
  for pts in [[[150,3.4],[162,3.4],[155,12.3]],[[150,76.6],[162,76.6],[155,67.7]]]:
   rear=rear+m.CrossSection.hull_points(pts).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0))
 rear=rear-insert_pocket(x,y,3,True)-insert_pocket(x,y,77,False)
# Rear face ports; recess gives direct access to the relocated board USB socket.
usb_access=box(40.1,160,8.5,22,22,19)
rear=rear-usb_access
connector_cut=cyl(12.4,8).rotate((-90,0,0)).translate((87.5,175,13))
rear=rear-connector_cut
def axis_y(d,h,y0,dtop=None):
 return m.Manifold.cylinder(h,d/2,(d if dtop is None else dtop)/2,circular_segments=96).rotate((-90,0,0)).translate((123,y0,13))
stub=axis_y(6,9,168)+axis_y(6.4,2,170,6)+axis_y(5.6,2.5,168,6.4)+axis_y(12,1,176.5)
rear=(rear+stub)-axis_y(4,14,167)
assert mesh(rear).bounds[1,1]<=180.00001
# All cap fasteners: M3x8 countersunk from base/top into the four receiving posts.
for x,y in front_axes+rear_axes:
 base=base-cyl(3.4,5,x,y,-1)-m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0))
 top=top-cyl(3.4,5,x,y,76.8)-m.Manifold.cylinder(1.5,1.7,3.2,circular_segments=96).translate((x,y,78.5))
# Components and shell pieces must not cross one another in the final assembly.
parts={'base':base,'tapa':top,'frontal':front,'trasera':rear,'plataforma':plate,'bomba':pump,'Arduino':arduino}
checks={}
for i,a in enumerate(parts):
 for bb in list(parts)[i+1:]:
  vol=abs((parts[a]^parts[bb]).volume());checks[a+'/'+bb]=vol
  assert vol<1e-4,(a,bb,vol)
for name in ['base','tapa','frontal','trasera','plataforma']:
 assert len(parts[name].decompose())==1,(name,len(parts[name].decompose()))
 ob=mesh(parts[name]);assert ob.is_watertight and ob.is_winding_consistent,name
# Test outside-to-inside assembly every0.5mm over40mm travel for both caps.
for distance in [i/2 for i in range(81)]:
 for cap,direction in [(front,-1),(rear,1)]:
  moving=cap.translate((0,direction*distance,0))
  for other in [base,top,arduino,pump,plate]:assert abs((moving^other).volume())<1e-4,('insertion',direction,distance)
# Keep at least3mm floor margin around all board and suspension feet relative to vents.
for x,y,radius in [(x,y,7.25) for x,y in mega_holes]+[(x,y,10) for x,y in g['axes']]:
 safe=cyl(radius*2,2.98,x,y,.01)
 for opening in vent_cuts:assert (safe^opening).volume()<1e-5,('vent',x,y)
assert all(y+4.25<160-3 for x,y in mega_holes)
seat_count=0
for solid,centres,entry,up in [(base,mega_holes,11,False),(base,g['axes'],11,False),(top,closure,20.3,True),(front,front_axes,3,True),(front,front_axes,77,False),(rear,rear_axes,3,True),(rear,rear_axes,77,False)]:
 for x,y in centres:
  probe=cyl(4.38,4.98,x,y,entry+.01 if up else entry-4.99)
  assert abs((solid^probe).volume())<1e-5
  seat_count+=1
assert seat_count==22
lcd_clearance=box(15.8,-17,9.8,88.4,17,60.4)
switch_clearance=box(118.15,-18.5,27.9,12.7,22.4,19.2)
for ref in [lcd_clearance,switch_clearance]:
 for other in [base,top,plate,pump,arduino,rear]:assert abs((ref^other).volume())<1e-4
for dx,dy,dz in [(0,0,-1),(0,0,1),(-.5,0,0),(.5,0,0),(0,-.5,0),(0,.5,0)]:
 moving=plate.translate((dx,dy,dz))+pump.translate((dx,dy,dz))
 for other in [base,top,front,rear,arduino,lcd_clearance,switch_clearance]:assert abs((moving^other).volume())<1e-4,('suspension',dx,dy,dz)
usb_bounds=mesh(usb).bounds
report=dict(revision='C029 PREVIA',exterior_mm=[143,200,80],reparto=[20,160,20],Arduino_desplazamiento_y=-8,Arduino_apoyos=mega_holes,Arduino_apoyo_distancia_min_junta=160-max(y+4.25 for x,y in mega_holes),USB_retranqueado_desde_trasera=180-float(usb_bounds[1,1]),USB_abertura_mm=[22,19],tetones_exteriores=False,tubo_interior=6,alojamiento_insertos=[4.4,5],cantidad_insertos=22,cierre_cuerpo_ejes=closure,trasera_ejes=rear_axes,rejillas_centros=vent_centres,verificaciones=checks,mallas_cerradas=True,ensamblaje_caps_81_posiciones=True,prueba_fisica=False,pendientes=['Volumen PCB LCD real y cables','Forma real del cable USB para abertura22x19 y retranqueo8.26','Conector y radio cristal reales','Bomba, muelles y prueba termica'],STL_entrega=False)
(OUT/'Ajustes_y_verificacion_C029.json').write_text(json.dumps(report,indent=2),encoding='utf8')
report.update(alojamientos_sondeados=seat_count,movimiento_suspension_muestreado='Z+/-1mm; XY+/-0.5mm; no ensayo dinamico',LCD_interruptor_envolventes_estimadas_sin_interseccion=True,trasera_rebajes_locales_labio_inferior_para_postes_Arduino=True)
(OUT/'Ajustes_y_verificacion_C029.json').write_text(json.dumps(report,indent=2),encoding='utf8')
# Store precise review models as3MF-independent binary meshes only for preview tooling.
# No manufacturing STL export until the user approves the preview.
im=Image.new('RGB',(1900,1180),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1180,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
cols={'base':[188,198,208],'plataforma':[57,137,198],'bomba':[94,104,116],'Arduino':[54,149,103],'frontal':[137,184,218],'trasera':[158,202,179]}
openitems=[(mesh(parts[k]),np.array(cols[k])) for k in cols]
render(openitems,[1,-1.3,2],np.array([71.5,80,20]),4.2,600,615,[10,200,1200,1020])
# Rear cap from the outside, slightly offset sideways to show its20mm return.
render([(mesh(rear),np.array(cols['trasera']))],[.2,1,.15],np.array([71.5,170,40]),3.9,1545,470,[1220,210,1880,715])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,30),'C029 | Caja ajustada: frontal20 + cuerpo160 + trasera20 mm',font=b(35),fill=ink)
d.text((40,88),'Ancho143 · fondo200 · alto80 mm. Arduino adelantado8 mm; sus seis apoyos quedan en la base.',font=f(26),fill=muted)
d.text((40,160),'Conjunto abierto, sin tapa, con bomba y plataforma',font=b(25),fill=ink)
d.text((1240,160),'Trasera separada: vista exterior',font=b(25),fill=ink)
d.line([(1210,150),(1210,1030)],fill='#d1d9e0',width=2)
for label,yy in [('USB: acceso22 x19 mm',760),('Conector central: hueco12,4 mm',805),('Tubo: orificio exterior a ras',850),('Teton solo interior para tubo6 mm',895),('USB hundido8,3 mm: comprobar cable',960)]:d.text((1250,yy),label,font=f(24),fill=muted)
d.text((40,1045),'Comprobados: cruces entre piezas, recorrido de ambos extremos y apoyo macizo junto a las rejillas.',font=f(25),fill='#2d7652')
d.text((40,1090),'22 insertos ruthex M3x5x4. Cierre trasero adelantado16 mm. Sin alargar el suelo fuera del cuerpo.',font=f(24),fill=muted)
d.text((40,1135),'Previa CAD, sin STL nuevos. Medidas de LCD, cable USB, bomba y conector reales pendientes.',font=f(23),fill=muted)
im.save(OUT/'Previa_ajustes_C029.png')
print((OUT/'Previa_ajustes_C029.png').resolve());print(json.dumps(report,indent=2))

