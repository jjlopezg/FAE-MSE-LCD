from pathlib import Path
import json
out=Path('outputs/Caja_DME_C038_PREVIA');out.mkdir(exist_ok=True)
source=Path('work/previa_c037.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
source=source.replace('outputs/Caja_DME_C037_PREVIA','outputs/Caja_DME_C038_PREVIA/Origen_C037')
c={};exec(compile(source,'origen_C037','exec'),c)
globals().update({k:c[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','base','top','front','rear','new_plate','pump','arduino']})
rounded=c['c']['rounded']
limit=rounded(143,75,6).extrude(220).rotate((90,0,0)).translate((0,190,0))
new_front=front^limit;new_rear=rear^limit
for cap in [new_front,new_rear]:
 assert len(cap.decompose())==1
 ob=mesh(cap);assert ob.is_watertight and ob.is_winding_consistent
 for other in [base,top,new_plate,pump,arduino]:assert abs((cap^other).volume())<1e-4
for distance in [i/2 for i in range(81)]:
 for cap,direction in [(new_front,-1),(new_rear,1)]:
  moving=cap.translate((0,direction*distance,0))
  for other in [base,top,new_plate,pump,arduino]:assert abs((moving^other).volume())<1e-4
report=dict(revision='C038 PREVIA',causa='Hombro interior construido con perfil exterior cuadrado sin recortar a R6 en C036/C037',correccion='Recortar frontal y trasera al contorno redondeado exterior R6',volumen_eliminado_mm3=dict(frontal=front.volume()-new_front.volume(),trasera=rear.volume()-new_rear.volume()),sin_cambios='Agujeros,insertos,cristal,interruptor,tubo,base,tapa y plataforma de C037',medidas=[143,200,75],mallas_cerradas=True,recorrido_comprobado=True,STL_generados=False)
(out/'Correccion_bordes_C038.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1900,1180),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1180,1900),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
def printed(solid):
 s=solid.rotate((90,0,0));ob=mesh(s);return s.translate(tuple(-ob.bounds[0]))
old=printed(front);fixed=printed(new_front)
# Removed squares painted red; both are actual assembled exact geometry.
render([(mesh(printed(front)^printed(new_front)),np.array([198,172,121])),(mesh(old-fixed),np.array([207,74,57]))],[1,-1.5,1.3],np.array([71.5,37.5,10]),4.7,465,470,[10,200,930,800])
render([(mesh(fixed),np.array([133,177,206]))],[1,-1.5,1.3],np.array([71.5,37.5,10]),4.7,1410,470,[970,200,1880,800])
# Close-up one corner of each cap in printing orientation.
cut=m.Manifold.cube((20,20,25)).translate((0,0,-1))
render([(mesh(old^cut),np.array([198,172,121])),(mesh((old-fixed)^cut),np.array([207,74,57]))],[1,-1.5,1.1],np.array([9,8,10]),9.5,410,880,[20,720,900,1040])
render([(mesh(fixed^cut),np.array([133,177,206]))],[1,-1.5,1.1],np.array([9,8,10]),9.5,1355,880,[970,720,1880,1040])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50';muted='#53677a'
d.text((40,30),'C038 | Correccion del reborde de frontal y trasera',font=b(37),fill=ink)
d.text((40,90),'El hombro interior cuadrado sobresalia del contorno R6. Se ajusta a la misma curva exterior.',font=f(26),fill=muted)
d.text((60,165),'C037 · reborde anterior',font=b(27),fill='#9e4935')
d.text((1000,165),'C038 · propuesta corregida',font=b(27),fill='#327653')
d.line([(950,165),(950,1030)],fill='#d1dbe3',width=2)
d.text((40,1060),'Rojo:material sobrante. El mismo recorte se aplica a frontal y trasera; no cambia los taladros.',font=f(25),fill=muted)
d.text((40,1110),'Encajes y mallas comprobados digitalmente. Solo previa:el paquete entregado sigue siendo C037.',font=f(24),fill='#327653')
im.save(out/'Previa_bordes_C038.png')
print((out/'Previa_bordes_C038.png').resolve());print(json.dumps(report,ensure_ascii=False,indent=2))
