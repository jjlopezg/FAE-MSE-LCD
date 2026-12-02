from pathlib import Path
import json,math
out=Path('outputs/Caja_DME_C039_PREVIA');out.mkdir(exist_ok=True)
source=Path('work/previa_c038.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
source=source.replace('outputs/Caja_DME_C038_PREVIA','outputs/Caja_DME_C039_PREVIA/Origen_C038')
c={};exec(compile(source,'origen_C038','exec'),c)
globals().update({k:c[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','base','top','new_front','new_rear','new_plate','pump','arduino']})
orig=c['c']['c']['inner'];cyl=orig['cyl'];box=orig['box'];add=orig['add'];insert_pocket=orig['insert_pocket']
old_plate=new_plate
# Free the physically obstructed left/front suspension ear without shifting pump.
old_axis=(23,18);new_axis=(18,18)
fill=cyl(6.4,3,23,18,20)
circle=[[18+6.5*math.cos(t),18+6.5*math.sin(t)] for t in np.linspace(0,2*math.pi,96,endpoint=False)]
root=[[27,7],[40,7],[40,29],[27,29]]
new_ear=m.CrossSection.hull_points(root+circle).extrude(3).translate((0,0,20))
plate=(old_plate+fill+new_ear)-cyl(6.4,6,18,18,19)
old_mount=orig['g']['mounts'][0]
new_base=(base-old_mount)+old_mount.translate((-5,0,0))
new_base=new_base-insert_pocket(18,18,11,False)
axes=[(18,18),(127,18),(83,124),(127,109)]
# Underside stiffeners:2mm deep,2.4mm thick; stop before every tie route.
raw=[box(29,10,18,90,2.4,2.05),box(29,38,18,90,2.4,2.05),box(30,10,18,2.4,31,2.05),box(116,10,18,2.4,106,2.05),box(84,41,18,2.4,75,2.05),box(85,113.6,18,33.4,2.4,2.05),box(22,16.8,18,18,2.4,2.05)]
section=plate.slice(21).extrude(2.05).translate((0,0,18))
ribs=add(raw)^section
for x,y in axes:ribs=ribs-cyl(16,5,x,y,17)
# Recesses for pump fixing washers/nuts and the two3.6/4.8mm wide tie routes.
for x in [64,84]:ribs=ribs-orig['slot'](x,51,20,10).translate((0,0,18))
for y in [70,103]:ribs=ribs-box(86.5,y-3.5,17,29,7,5)
new_plate=plate+ribs
for x,y in axes:new_plate=new_plate-cyl(6.4,6,x,y,17)
assert len(new_plate.decompose())==1
assert len(new_base.decompose())==1
for ob in [new_plate,new_base]:assert mesh(ob).is_watertight and mesh(ob).is_winding_consistent
ties=c['c']['ties']
components={'base':new_base,'tapa':top,'frontal':new_front,'trasera':new_rear,'plataforma':new_plate,'bomba':pump,'Arduino':arduino}
checks={}
for i,a in enumerate(components):
 for bb in list(components)[i+1:]:
  vol=abs((components[a]^components[bb]).volume());checks[a+'/'+bb]=vol;assert vol<1e-4,(a,bb,vol)
for t in ties:
 assert abs((t^new_plate).volume())<1e-4
for dx,dy,dz in [(0,0,-1),(0,0,1),(-.5,0,0),(.5,0,0),(0,-.5,0),(0,.5,0)]:
 moving=add([new_plate,pump]+ties).translate((dx,dy,dz))
 for other in [new_base,top,new_front,new_rear,arduino]:assert abs((moving^other).volume())<1e-4,('movimiento',dx,dy,dz)
# Keep space under suspension seats for flanges/springs; ribs stop at8mm radius.
for x,y in axes:assert abs((ribs^cyl(16,3,x,y,17)).volume())<1e-5
assert abs((pump^cyl(8,48,18,18,23)).volume())<1e-4
report=dict(revision='C039 PREVIA',oreja_izquierda_antes=[23,18],oreja_izquierda_propuesta=[18,18],desplazamiento_oreja_x=-5,apoyo_base_desplazado=True,bomba_anclajes_y_bridas='Sin desplazar; se conserva montaje de dos tornillos de la foto',nervios_inferiores=dict(espesor=2.4,altura=2,z=[18,20],exclusion_radio_apoyos=8,pasos_brida_libres=True,asientos_tornillos_bomba_libres=True),plataforma_ancho=mesh(new_plate).extents.tolist(),intersecciones_mm3=checks,movimiento_muestreado=True,correccion_rebordes_C038_incluida=True,pendiente='Medir oreja/bomba real:5mm es propuesta basada en foto, no una holgura fisica confirmada',STL_generados=False)
(out/'Cambios_C039.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1210),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1210,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
blue=np.array([69,143,197]);gold=np.array([217,165,73]);gray=np.array([102,112,124])
render([(mesh(new_plate),blue),(mesh(pump),gray)]+[(mesh(t),gold) for t in ties],[1,-1.3,2.1],np.array([73,67,35]),4.7,545,575,[10,190,1100,1000])
flip=lambda solid:solid.rotate((180,0,0)).translate((0,135,23))
render([(mesh(flip(plate)),blue),(mesh(flip(ribs)),gold)],[1,-1.25,2.4],np.array([73,67,2]),4.4,1515,570,[1135,190,1880,1000])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,30),'C039 | Oreja separada de la bomba y nervios inferiores',font=b(36),fill=ink)
d.text((40,90),'Propuesta:oreja y apoyo5 mm hacia fuera. Bomba y sus dos anclajes conservan su posicion.',font=f(26),fill=muted)
d.text((40,160),'Vista montada · dos bridas conservadas',font=b(25),fill=ink)
d.text((1160,160),'Cara inferior · nervios nuevos en dorado',font=b(25),fill=ink)
d.line([(1120,150),(1120,1005)],fill='#d1dbe3',width=2)
d.text((40,1035),'Nervios de2 mm de alto y2,4 mm de espesor; pasos libres para bridas, muelles y tornillos.',font=f(25),fill=muted)
d.text((40,1080),'La oreja pasa de X23 a X18 y su poste de base acompana el cambio. No aumenta la altura de la bomba.',font=f(24),fill=muted)
d.text((40,1125),'Falta comprobar si5 mm bastan en la bomba real. Mallas y movimiento verificados digitalmente.',font=f(24),fill='#2e7955')
d.text((40,1170),'Solo imagen previa; sin STL nuevos. Se conserva tambien la correccion del reborde C038.',font=f(23),fill=muted)
im.save(out/'Previa_C039.png')
print((out/'Previa_C039.png').resolve());print(json.dumps(report,ensure_ascii=False,indent=2))
