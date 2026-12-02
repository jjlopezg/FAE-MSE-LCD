from pathlib import Path
import json
out=Path('outputs/Caja_DME_C053_PREVIA');out.mkdir(exist_ok=True)
source=Path('work/previa_c039.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
source=source.replace('outputs/Caja_DME_C039_PREVIA','outputs/Caja_DME_C053_PREVIA/Origen_C039')
c={};exec(compile(source,'origen_C039','exec'),c)
globals().update({k:c[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','new_base','top','new_front','new_rear','new_plate','pump','arduino','cyl','box','add','insert_pocket']})
rounded=c['c']['rounded'];H=75
rear=new_rear
def axis(d,h,y0,x,z,dtop=None):
 return m.Manifold.cylinder(h,d/2,(d if dtop is None else dtop)/2,circular_segments=96).rotate((-90,0,0)).translate((x,y0,z))
def stub(z):return axis(6,9,168,123,z)+axis(6.4,2,170,123,z,6)+axis(5.6,2.5,168,123,z,6.4)+axis(12,1,176.5,123,z)
# Remove the complete old nipple, then restore the original flat rear face.
rear=rear-stub(13)
rear=rear+axis(12,3,177,123,13)
# Restore only face material; do not create an internal shroud over the PCB.
rear=rear+box(40.1,177,8.5,22,3,19)
rear=rear-box(43.1,175,11.5,16,8,13)
# Keep the lower round connector aligned to the new USB bottom at11.5mm.
rear=rear+axis(12.4,3,177,87.5,14.7)
rear=rear-axis(11.4,8,175,87.5,17.2)
# Close the former 1mm hole completely.
rear=rear+axis(1,3,177,105.25,13)

rear=(rear+stub(37.5))-axis(4,14,167,123,37.5)
for x in [35.75,107.25]:rear=rear-axis(16,8,175,x,58)
# Third upper screw and RX-M3x5x4 receiver, coordinated with top-shell bore.
middle=(71.5,165)
x,y=middle
central=add([cyl(10,9.3,x,y,62.7),box(x-5,165,69.5,10,7,2.2)])
for dx in [-3.5,1.1]:
 central=central+m.CrossSection.hull_points([[160,71.6],[172,71.6],[165,62.7]]).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0))
rear=rear+central
rear=rear-insert_pocket(x,y,72,False)
new_top=top-cyl(3.4,5,x,y,71.8)-m.Manifold.cylinder(1.5,1.7,3.2,circular_segments=96).translate((x,y,73.5))
# Fill the gap continuously around the frame; preserve the outside R6 profile.
ring_profile=rounded(143,H,6)-rounded(133.2,H-9.8,1.1).translate((4.9,4.9))
bridge=ring_profile.extrude(1.7).rotate((90,0,0)).translate((0,173.5,0))
rear=rear+bridge
limit=rounded(143,H,6).extrude(220).rotate((90,0,0)).translate((0,190,0))
rear=rear^limit
# Extend all 16 peripheral ribs from the face to the inner end of the locating rim.
extended=[]
for x in [46,97]:
 for pts in [[[160,4.8],[177.3,4.8],[177.3,9.2]],[[160,H-4.8],[177.3,H-4.8],[177.3,H-9.2]]]:
  extended.append(m.CrossSection.hull_points(pts).extrude(2.4).rotate((90,0,90)).translate((x-1.2,0,0)))
for z in [18,37.5,57]:
 for pts in [[[4.8,160],[4.8,177.3],[9.2,177.3]],[[138.2,160],[138.2,177.3],[133.8,177.3]]]:
  extended.append(m.CrossSection.hull_points(pts).extrude(2.4).translate((0,0,z-1.2)))
# Wider feet tie each insert receiver into its adjacent peripheral wall.
feet=[]
for x in [74,127]:feet.append(box(x-6,162,4.8,12,15.3,2.4))
for x in [16,71.5,127]:feet.append(box(x-6,162,67.8,12,15.3,2.4))
insert_feet=add(feet)
rib_extensions=add(extended)+insert_feet
# Keep connector insertion paths clear through the new gussets.
protected=box(43.1,154,11.5,16,30,13)+axis(11.4,30,154,87.5,17.2)+axis(16,30,154,35.75,58)+axis(16,30,154,107.25,58)+axis(12,30,154,123,37.5)
rib_extensions=rib_extensions-protected
rear=(rear+rib_extensions)^limit
for x,y in [(74,165),(127,165)]:rear=rear-insert_pocket(x,y,3,True)
for x,y in [(16,165),(71.5,165),(127,165)]:rear=rear-insert_pocket(x,y,72,False)
# Solid necks merge the cylindrical insert receivers directly into the wall.
upper_necks=add([box(x-5,165,62.7,10,12.3,9.3) for x in [16,71.5,127]])
rear=(rear+upper_necks)^limit
rib_extensions=rib_extensions+upper_necks
for x,y in [(16,165),(71.5,165),(127,165)]:rear=rear-insert_pocket(x,y,72,False)
# Remove the old lateral gussets/feet while preserving posts, solid necks and shell.
old_upper=[]
post_solids=[]
for x in [16,71.5,127]:
 post_solids.append(cyl(10,9.3,x,165,62.7))
 old_upper.append(box(x-6,162,67.8,12,15.3,2.4))
 for dx in [-3.5,1.1]:
  old_upper.append(m.CrossSection.hull_points([[160,71.6],[172,71.6],[165,62.7]]).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0)))
original_shell=c['c']['c']['c']['make_cap'](False)^limit
protected_structure=original_shell+bridge+upper_necks+add(post_solids)
removed_wrap=add([box(x-6.01,159.9,62.69,12.02,17.41,9.32) for x in [16,71.5,127]])-protected_structure
region=add([box(x-6.01,159.9,62.69,12.02,17.41,9.32) for x in [16,71.5,127]])
rear=(rear-region)+(protected_structure^region)
for x in [16,71.5,127]:rear=rear-insert_pocket(x,165,72,False)
# Apply the same simple cylindrical post and solid neck to the two lower receivers.
lower_necks=add([box(x-5,165,3,10,12.3,9.3) for x in [74,127]])
lower_posts=add([cyl(10,9.3,x,165,3) for x in [74,127]])
lower_region=add([box(x-6.01,159.9,2.99,12.02,17.41,9.32) for x in [74,127]])
lower_structure=original_shell+bridge+lower_necks+lower_posts
rear=(rear-lower_region)+(lower_structure^lower_region)
rib_extensions=rib_extensions+lower_necks
for x in [74,127]:rear=rear-insert_pocket(x,165,3,True)
# Discard a zero-volume remnant exposed by removal of the old lower gusset.
rear=add([component for component in rear.decompose() if abs(component.volume())>1e-6])
# Match the approved rear treatment on the front: continuous bridge and plain post necks.
front_bridge=bridge.mirror((0,1,0)).translate((0,160,0))
front_necks=add([box(x-5,-17.3,z,10,12.3,9.3) for x in [10,133] for z in [3,62.7]])
front_posts=add([cyl(10,9.3,x,-5,z) for x in [10,133] for z in [3,62.7]])
front_regions=add([box(x-6.01,-17.31,z,12.02,17.41,9.32) for x in [10,133] for z in [2.99,62.69]])
front_shell=c['c']['c']['c']['make_cap'](True)^limit
front_structure=front_shell+front_bridge+front_necks+front_posts
frontpanel=new_front+front_bridge
frontpanel=(frontpanel-front_regions)+(front_structure^front_regions)
for x in [10,133]:
 frontpanel=frontpanel-insert_pocket(x,-5,3,True)-insert_pocket(x,-5,72,False)
# Preserve the exact established LCD, glass and switch apertures after rebuilding post regions.
front_original=c['c']['c']['c']
for key in ['lcd','glass','switch','switch_rebate']:frontpanel=frontpanel-front_original[key]
frontpanel=frontpanel-front_original['shell']
front_highlight=front_bridge+front_necks
assert len(frontpanel.decompose())==1
assert mesh(frontpanel).is_watertight and mesh(frontpanel).is_winding_consistent
for x in [10,133]:
 for entry in [3.01,67.01]:assert abs((frontpanel^cyl(4.38,4.98,x,-5,entry)).volume())<1e-5
lcd_reference=c['c']['c']['c']['lcd']
assert abs((frontpanel^lcd_reference).volume())<1e-4
for distance in [i/2 for i in range(81)]:
 moving=frontpanel.translate((0,-distance,0))
 for other in [new_base,new_top,rear,new_plate,pump,arduino]:assert abs((moving^other).volume())<1e-4
# Fill the whole recessed peripheral channel, not only the narrow transition strip.
full_front_fill=ring_profile.extrude(6.7).rotate((90,0,0)).translate((0,-10.3,0))
frontpanel=(frontpanel+full_front_fill)^limit
frontpanel=frontpanel-front_original['shell']
for key in ['lcd','glass','switch','switch_rebate']:frontpanel=frontpanel-front_original[key]
for x in [10,133]:frontpanel=frontpanel-insert_pocket(x,-5,3,True)-insert_pocket(x,-5,72,False)
frontpanel=frontpanel.simplify(0.001)
front_highlight=front_highlight+full_front_fill
assert len(frontpanel.decompose())==1
assert mesh(frontpanel).is_watertight and mesh(frontpanel).is_winding_consistent
assert abs((frontpanel^lcd_reference).volume())<1e-4
for distance in [i/2 for i in range(81)]:
 moving=frontpanel.translate((0,-distance,0))
 for other in [new_base,new_top,rear,new_plate,pump,arduino]:assert abs((moving^other).volume())<1e-4
# Fill the rear channel over its entire depth; retain all insertion clearances.
full_rear_fill=ring_profile.extrude(6.7).rotate((90,0,0)).translate((0,177,0))
rear=(rear+full_rear_fill)^limit
for x,y in [(74,165),(127,165)]:rear=rear-insert_pocket(x,y,3,True)
for x,y in [(16,165),(71.5,165),(127,165)]:rear=rear-insert_pocket(x,y,72,False)
rear=rear.simplify(.001)
# Increase only the glass seating depth by 0.3mm (1.0 -> 1.3).
glass_deeper=rounded(104.6,72.5,4.2).extrude(1.31).rotate((90,0,0)).translate((6.7,-18.7,1.25))
frontpanel=(frontpanel-glass_deeper).simplify(.001)
assert mesh(frontpanel).is_watertight and mesh(frontpanel).is_winding_consistent
assert abs((frontpanel^glass_deeper).volume())<1e-4
for px in [10,133]:
 for pz in [3.01,67.01]:assert abs((frontpanel^cyl(4.38,4.98,px,-5,pz)).volume())<1e-5
parts={'base':new_base,'tapa':new_top,'frontal':frontpanel,'trasera':rear,'plataforma':new_plate,'bomba':pump,'Arduino':arduino}
checks={}
for i,a in enumerate(parts):
 for b in list(parts)[i+1:]:
  vol=abs((parts[a]^parts[b]).volume());checks[a+'/'+b]=vol;assert vol<1e-4,(a,b,vol)
for name in ['tapa','trasera']:
 assert len(parts[name].decompose())==1,name
 ob=mesh(parts[name]);assert ob.is_watertight and ob.is_winding_consistent,name
for distance in [i/2 for i in range(81)]:
 moving=rear.translate((0,distance,0))
 for other in [new_base,new_top,new_front,new_plate,pump,arduino]:assert abs((moving^other).volume())<1e-4
for opening in [box(43.1,175,11.5,16,8,13),axis(11.4,8,175,87.5,17.2),axis(16,8,175,35.75,58),axis(16,8,175,107.25,58),axis(4,14,167,123,37.5)]:assert abs((rear^opening).volume())<1e-4
for px,pz in [(16,67.01),(71.5,67.01),(127,67.01),(74,3.01),(127,3.01)]:assert abs((rear^cyl(4.38,4.98,px,165,pz)).volume())<1e-5
assert abs((new_top^cyl(3.2,4,71.5,165,71.7)).volume())<1e-5
assert mesh(rear).bounds[1,1]<=180.000001
assert abs((rear ^ axis(0.98,2.98,177.01,105.25,13)).volume()-axis(0.98,2.98,177.01,105.25,13).volume())<1e-5
# Inspect overlap of old peripheral ribs with the new continuous bridge.
report=dict(revision='C053 PREVIA',componente_modificado='frontal y trasera',rebaje_cristal=dict(anterior_mm=1,nuevo_mm=1.3,incremento_mm=.3,ancho_alto_mm=[104.6,72.5]),canal_trasera=dict(relleno_completo=True,zona_y=[170.3,177]),relleno_completo_canal=dict(zona_y=[-17,-10.3],continuo=True,holgura_encaje_conservada=True),frontal=dict(postes=4,diametro_poste=10,cuello_ancho=10,cuello_alto=9.3,union_maciza=True,aletas_laterales=False,hueco_relleno=True,LCD_sin_interferencia=True),postes_inferiores=dict(cantidad=2,diametro=10,altura=9.3,union_pared='cuello macizo sin refuerzos laterales',ancho_cuello=10),postes_superiores=dict(cantidad=3,diametro=10,altura=9.3,union_pared="cuello macizo sin refuerzos laterales",ancho_cuello=10,alto_cuello=9.3,alojamiento_inserto=[4.4,5]),nervios=dict(cantidad=10,saliente_interior_mm=4.4,alcance_y=[160,177.3],bases_insertos_unidas_a_pared=dict(cantidad=5,ancho=12,espesor=2.4)),USB=dict(antes=[22,19],nuevo=[16,13],centro_xz=[51.1,18],borde_inferior=11.5,referencia='3mm menos por cada borde'),conector_redondo=dict(diametro=11.4,centro_xz=[87.5,17.2],borde_inferior=11.5),succion=dict(centro_xz=[123,37.5],tubo_interior=6,paso=4,exterior_raso=True),agujero_pequeno=dict(eliminado=True),superiores=[dict(diametro=16,centro_xz=[35.75,58]),dict(diametro=16,centro_xz=[107.25,58])],nuevo_tornillo_superior=dict(eje_xy=[71.5,165],tornillo='M3x8 avellanado90',inserto='ruthex RX-M3x5x4'),cantidad_insertos=23,tornillos_extremos_M3x8=9,relleno_hueco=dict(tipo='Anillo continuo interior entre nervios y marco',zona_y=[171.8,173.5],profundidad=1.7,holgura_encaje_original_conservada=True),intersecciones_mm3=checks,mallas_cerradas=True,ensamblaje_81_posiciones=True,pendientes=['La abertura USB16x13 se verifica con el conector modelado;comprobar carcasa del cable real por el retranqueo8.26mm','Medidas reales y pruebas de C039 siguen pendientes'],STL_generados=False)
(out/'Cambios_C053.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1240),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1240,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
render([(mesh(frontpanel-front_highlight),np.array([163,187,205])),(mesh(front_highlight^frontpanel),np.array([219,169,78]))],[.07,1,.2],np.array([71.5,-8,37.5]),5.7,535,485,[10,200,1090,850])
render([(mesh(rear-full_rear_fill),np.array([163,187,205])),(mesh(full_rear_fill^rear),np.array([219,169,78]))],[.07,-1,.2],np.array([71.5,168,37.5]),4.5,1500,445,[1120,210,1880,775])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,30),'C053 | Trasera rellenada y rebaje del cristal a 1,3 mm',font=b(34),fill=ink)
d.text((40,88),'Trasera: canal relleno en los cuatro lados. Frontal: rebaje del cristal 0,3 mm mas profundo.',font=f(26),fill=muted)
d.text((40,160),'FRONTAL · asiento del cristal de 1,3 mm',font=b(24),fill=ink)
d.text((1140,160),'TRASERA · dorado: canal rellenado',font=b(23),fill=ink)
d.line([(1105,160),(1105,1050)],fill='#d1dbe3',width=2)
for text,y in [('Cristal: asiento de 1 a 1,3 mm.',840),('Ventana LCD e interruptor conservados.',885),('Trasera: canal relleno por completo.',930),('Alojamientos para insertos libres.',975)]:d.text((1140,y),text,font=f(23),fill=muted)
d.text((40,1070),'Comprobados encajes y alojamientos. Huecos rellenados solo en la trasera; frontal: rebaje +0,3 mm.',font=f(25),fill='#2e7955')
d.text((40,1120),'No cambia el ancho ni el alto del asiento del cristal: 104,6 x 72,5 mm.',font=f(24),fill='#945a2e')
d.text((40,1175),'Solo imagen previa;sin STL nuevos.',font=f(24),fill=muted)
im.save(out/'Previa_C053.png')
print((out/'Previa_C053.png').resolve());print(json.dumps(report,ensure_ascii=False,indent=2))
