from pathlib import Path
import json
out=Path('outputs/Caja_DME_C035_PREVIA');out.mkdir(exist_ok=True)
source=Path('work/origen_c031_para_c035.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
source=source.replace('outputs/Caja_DME_C031_PREVIA','outputs/Caja_DME_C035_PREVIA/Origen_C031')
source=source.replace('small_hole=cyl(.5,8)','small_hole=cyl(1,8)')
ctx={};exec(compile(source,'origen_C035','exec'),ctx)
globals().update({k:ctx[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','cyl','box','add','base','top','rear','front','plate','pump','arduino','insert_pocket']})
roof_ribs=[box(2.8,y-1.2,74,137.4,2.4,3.2) for y in [40,80,120]]
roof_ribs += [box(x-1.2,14,75,2.4,132,2.2) for x in [47,95]]
wall_ribs=[box(2.8,78.8,25.5,3.2,2.4,51.7),box(137,78.8,25.5,3.2,2.4,51.7)]
left=m.CrossSection.hull_points([[2.8,77.2],[11,77.2],[2.8,69]]).extrude(2.4).rotate((90,0,0)).translate((0,81.2,0))
corners=[left,left.mirror((1,0,0)).translate((143,0,0))]
reinforcement=add(roof_ribs+wall_ribs+corners)
new_top=top+reinforcement
extra_hole=cyl(1,8).rotate((-90,0,0)).translate((105.25,175,13))
new_rear=rear-extra_hole
extensions=[box(2.8,y,3,137.4,2,3) for y in [79,121]]
base_wall_ribs=[box(2.8,78.8,2.8,3.2,2.4,16.9),box(137,78.8,2.8,3.2,2.4,16.9)]
base_left=m.CrossSection.hull_points([[2.8,2.8],[11,2.8],[2.8,11]]).extrude(2.4).rotate((90,0,0)).translate((0,81.2,0))
base_corners=[base_left,base_left.mirror((1,0,0)).translate((143,0,0))]
base_additions=add(extensions+base_wall_ribs+base_corners)
new_base=add([base,base_additions])
# Recrop the blind receivers after joining ribs: their screw-tip relief must stay open.
inner=ctx['ctx']
for x,y in inner['mega_holes']:new_base=new_base-insert_pocket(x,y,11,False,False)
for x,y in inner['g']['axes']:new_base=new_base-insert_pocket(x,y,11,False)
parts={'base':new_base,'tapa':new_top,'frontal':front,'trasera':new_rear,'plataforma':plate,'bomba':pump,'Arduino':arduino}
checks={}
for i,a in enumerate(parts):
 for bb in list(parts)[i+1:]:
  vol=abs((parts[a]^parts[bb]).volume());checks[a+'/'+bb]=vol;assert vol<1e-4,(a,bb,vol)
for name in ['base','tapa','trasera']:
 ob=mesh(parts[name]);assert ob.is_watertight and ob.is_winding_consistent,name
 assert len(parts[name].decompose())==1,name
for distance in [i/2 for i in range(81)]:
 for cap,direction in [(front,-1),(new_rear,1)]:
  moving=cap.translate((0,direction*distance,0))
  for other in [new_base,new_top,arduino,pump,plate]:assert abs((moving^other).volume())<1e-4
for dx,dy,dz in [(0,0,-1),(0,0,1),(-.5,0,0),(.5,0,0),(0,-.5,0),(0,.5,0)]:
 moving=(plate+pump).translate((dx,dy,dz))
 for other in [new_base,new_top,front,new_rear,arduino]:assert abs((moving^other).volume())<1e-4
for cut in [extra_hole,ctx['small_hole']]:assert abs((new_rear^cut).volume())<1e-5
report=dict(revision='C035 PREVIA',techo_conservado=dict(transversales=3,longitudinales=2),nervios_verticales_paredes=2,nervios_por_pared=1,centro_y=80,uniones_triangulares=2,base_transversales_centros_y=[80,122],base_nervios_verticales=2,base_nervios_verticales_y=80,base_nervios_verticales_max_z=19.7,base_central_desplazado_mm=2,base_transversales_ancho=137.4,base_transversales_espesor_altura=[2,3],agujeros_pequenos=[dict(diametro=1,x=107.25,z=58),dict(diametro=1,x=105.25,z=13)],conector_redondo_centro_z=14.7,exterior=[143,200,80],intersecciones_mm3=checks,encaje_recorrido_81_posiciones=True,mallas_cerradas=True,movimiento_suspension_muestreado=True,STL_generados=False,prueba_fisica=False)
(out/'Cambios_C035.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1460),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1460,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
flip=lambda solid:solid.rotate((180,0,0)).translate((0,160,80))
render([(mesh(flip(top)),np.array([168,189,205])),(mesh(flip(reinforcement)),np.array([212,165,79]))],[1,-1.3,2.2],np.array([71.5,80,25]),3.7,490,540,[20,170,970,930])
# Roof removed from display: expose base and extended cross ribs, but retain all support geometry.
render([(mesh(new_base-base_additions),np.array([168,189,205])),(mesh(new_base^base_additions),np.array([212,165,79]))],[1,-1.3,2.3],np.array([71.5,80,10]),3.6,1450,530,[990,170,1880,930])
render([(mesh(new_rear),np.array([145,184,165]))],[0,1,.04],np.array([71.5,177,40]),3.0,450,1140,[30,965,920,1340])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,25),'C035 | Nervio central que sube por tapa y base',font=b(36),fill=ink)
d.text((40,82),'Tapa y base: solo el nervio central sube por las paredes. Los dos agujeros pequenos siguen en1 mm.',font=f(26),fill=muted)
d.text((40,145),'TAPA · nervio central que sube por ambos laterales',font=b(24),fill=ink)
d.text((1010,145),'BASE · solo el nervio central sube por las paredes',font=b(24),fill=ink)
d.line([(980,150),(980,930)],fill='#d2dbe3',width=2)
d.text((40,900),'Techo:3 transversales +2 longitudinales, conservados.',font=f(24),fill=muted)
d.text((1010,900),'Dorado: nervios hasta paredes; solo el central sube.',font=f(23),fill=muted)
d.text((990,1000),'TRASERA',font=b(28),fill=ink)
d.text((990,1055),'Superior:1 mm, centrado en su mitad.',font=f(26),fill=muted)
d.text((990,1105),'Inferior:1 mm entre teton y conector,',font=f(26),fill=muted)
d.text((990,1145),'alineado con el centro del teton.',font=f(26),fill=muted)
d.text((990,1210),'Agujero de15 mm conservado.',font=f(26),fill=muted)
d.text((990,1260),'Redondo inferior alineado con USB.',font=f(26),fill=muted)
# Highlight both1mm apertures without enlarging the actual model bores.
for xx,zz in [(107.25,58),(105.25,13)]:
 px=450-(xx-71.5)*3;py=1140-((zz-40)-.04*3)/(1+.04*.04)**.5*3
 d.ellipse((px-11,py-11,px+11,py+11),outline='#d69b35',width=3)
d.text((40,1385),'Encajes, mallas y movimientos comprobados digitalmente. Solo previa; no hay STL nuevos.',font=f(25),fill='#2e7955')
im.save(out/'Previa_C035.png')
print((out/'Previa_C035.png').resolve());print(json.dumps(report,ensure_ascii=False,indent=2))
