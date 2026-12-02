from pathlib import Path
import json
source=Path('work/origen_c029_para_c035.py').read_text(encoding='utf8').split('# Components and shell pieces')[0]
source=source.replace('outputs/Caja_DME_C029_PREVIA','outputs/Caja_DME_C031_PREVIA')
start=source.index('rear_axes=[(74,155),(127,155)]')
end=source.index('# Rear face ports;',start)
source=source[:start]+'''rear_axes=[(74,155),(127,155)]
rear_upper_axes=[(16,155),(127,155)]
for centres,upper_boss in [(rear_axes,False),(rear_upper_axes,True)]:
 for x,y in centres:
  z0=67.7 if upper_boss else 3
  rear=add([rear,cyl(10,9.3,x,y,z0),box(x-5,155,74.5 if upper_boss else 3.3,10,7,2.2)])
  for dx in [-3.5,1.1]:
   pts=[[150,76.6],[162,76.6],[155,67.7]] if upper_boss else [[150,3.4],[162,3.4],[155,12.3]]
   rear=rear+m.CrossSection.hull_points(pts).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0))
  rear=rear-insert_pocket(x,y,77 if upper_boss else 3,not upper_boss)
''' +source[end:]
start=source.index('for x,y in front_axes+rear_axes:')
source=source[:start]+'''for x,y in front_axes+rear_axes:
 base=base-cyl(3.4,5,x,y,-1)-m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0))
for x,y in front_axes+rear_upper_axes:
 top=top-cyl(3.4,5,x,y,76.8)-m.Manifold.cylinder(1.5,1.7,3.2,circular_segments=96).translate((x,y,78.5))
'''
source=source.replace('(87.5,175,13)', '(87.5,175,14.7)')
ctx={};exec(compile(source,'trasera_C031','exec'),ctx)
globals().update({k:ctx[k] for k in ['OUT','m','np','trimesh','Image','ImageDraw','ImageFont','mesh','cyl','box','add','base','top','rear','front','plate','pump','arduino','rear_axes','rear_upper_axes','insert_pocket']})
# Same16 peripheral ribs used on the frontal, mirrored next to the rear face.
ribs=[rib.mirror((0,1,0)).translate((0,140,0)) for rib in ctx['g']['wall_ribs']]
rear=add([rear]+ribs)
new_hole=cyl(15,8).rotate((-90,0,0)).translate((35.75,175,58))
small_hole=cyl(.5,8).rotate((-90,0,0)).translate((107.25,175,58))
both_holes=new_hole+small_hole
rear=rear-both_holes
assert len(rear.decompose())==1
ob=mesh(rear);assert ob.is_watertight and ob.is_winding_consistent
assert len(top.decompose())==1 and mesh(top).is_watertight
checks={}
for name,other in [('base',base),('tapa',top),('frontal',front),('plataforma',plate),('bomba',pump),('Arduino',arduino)]:
 v=abs((rear^other).volume());assert v<1e-4,(name,v);checks[name]=v
for distance in [i/2 for i in range(81)]:
 moving=rear.translate((0,distance,0))
 for other in [base,top,arduino,pump,plate]:assert abs((moving^other).volume())<1e-4
for centres,entry,up in [(rear_axes,3,True),(rear_upper_axes,77,False)]:
 for x,y in centres:
  assert abs((rear^cyl(4.38,4.98,x,y,entry+.01 if up else entry-4.99)).volume())<1e-5
assert abs((rear^both_holes).volume())<1e-5
report=dict(conector_centro_z=14.7,conector_borde_inferior=8.5,USB_borde_inferior=8.5,agujero_pequeno_diametro=0.5,agujero_pequeno_posicion=dict(x=107.25,z=58),revision='C031 PREVIA',tetones_superiores=rear_upper_axes,tetones_inferiores=rear_axes,distancia_lateral_ejes_superiores=16,nervios=16,nervios_posicion='interior junto a cara trasera',agujero_nuevo=dict(diametro=15,centro_x=35.75,centro_z=58),agujeros_superiores='centro de cada mitad de143mm; X desde izquierda interior',USB_y_resto_puertos='USB y tubo C029; conector central sube1.7mm',tapa_cambio='Taladro/avellanado superior X74 a16; base sin cambios',intersecciones_mm3=checks,ensamblaje_81_posiciones=True,STL_generados=False)
(OUT/'Cambios_trasera_C031.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1120),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1120,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
# Color new ribs separately to distinguish actual triangular gussets, not a bevel.
before_ribs=ctx['rear']-both_holes
render([(mesh(before_ribs),np.array([169,196,210]))]+[(mesh(rib-both_holes),np.array([214,167,85])) for rib in ribs],[.07,-1,.20],np.array([71.5,168,40]),6.0,550,510,[20,200,1110,860])
render([(mesh(rear),np.array([145,184,165]))],[0,1,.04],np.array([71.5,177,40]),4.5,1525,460,[1150,230,1890,740])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,30),'C031 | Agujeros superiores centrados en cada mitad',font=b(37),fill=ink)
d.text((40,90),'Diametros15 y0,5 mm a la misma altura58 mm. Redondo inferior alineado con el borde inferior del USB.',font=f(26),fill=muted)
d.text((40,165),'INTERIOR ·16 nervios triangulares junto a la cara',font=b(25),fill=ink)
d.text((1190,165),'EXTERIOR · reparto en dos mitades',font=b(24),fill=ink)
d.line([(1130,175),(1130,1000)],fill='#d2dbe2',width=2)
d.text((60,880),'Dorado: nervios nuevos, como en el frontal.',font=f(26),fill='#8c6427')
d.text((60,930),'Arriba: eje movido de X74 a X16; el otro sigue en X127.',font=f(24),fill=muted)
d.text((60,975),'Abajo: se mantienen X74 y X127 para salvar el Arduino.',font=f(24),fill=muted)
d.text((1190,795),'Centros separados71,5 mm',font=b(27),fill='#297b51')
d.text((1190,840),'15 mm:X35,75 | 0,5 mm:X107,25',font=f(23),fill=muted)
d.text((1190,885),'Medidas desde la izquierda interior.',font=f(23),fill=muted)
d.text((1190,925),'En la vista exterior aparecen invertidos.',font=f(23),fill=muted)
# Exact projection of upper hole centres in exterior view; outline only highlights the tiny hole.
for xx,label in [(107.25,'0,5 mm'),(35.75,'15 mm')]:
 px=1525-(xx-71.5)*4.5;py=460-((58-40)-.04*(180-177))/(1+.04*.04)**.5*4.5
 d.ellipse((px-13,py-13,px+13,py+13),outline='#438c65',width=2)
 d.line([(px,py-16),(px,230)],fill='#438c65',width=2)
 d.text((px-42,205),label,font=b(23),fill='#297b51')
for yy in range(280,650,18):d.line([(1525,yy),(1525,yy+8)],fill='#6f917e',width=2)
d.text((40,1060),'Previa CAD sin STL nuevos. Encaje, recorrido y separacion del Arduino comprobados digitalmente.',font=f(25),fill='#297b51')
im.save(OUT/'Previa_trasera_C031.png')
print((OUT/'Previa_trasera_C031.png').resolve());print(json.dumps(report,ensure_ascii=False,indent=2))
