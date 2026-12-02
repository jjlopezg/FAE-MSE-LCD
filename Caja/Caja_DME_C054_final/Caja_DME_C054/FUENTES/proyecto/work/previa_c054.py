from pathlib import Path
import json
out=Path('outputs/Caja_DME_C054_PREVIA');out.mkdir(exist_ok=True)
s=Path('work/previa_c053.py').read_text(encoding='utf8').split('\nim=Image.new')[0]
s=s.replace('outputs/Caja_DME_C053_PREVIA','outputs/Caja_DME_C054_PREVIA/Origen_C053')
g={};exec(compile(s,'C053','exec'),g)
globals().update({k:g[k] for k in ['m','np','Image','ImageDraw','ImageFont','mesh','cyl','box','add','new_base','new_top','frontpanel','rear','new_plate','pump','arduino']})
closure=g['c']['orig']['closure'];previous_base=new_base
pads=add([cyl(8.5 if x==7.5 else 10,1.3,x,y,19)-cyl(3.4,1.5,x,y,18.9) for x,y in closure])
new_base=(new_base+pads).simplify(.001)
assert len(new_base.decompose())==1
assert mesh(new_base).is_watertight and mesh(new_base).is_winding_consistent
checks={}
for name,solid in [('tapa',new_top),('frontal',frontpanel),('trasera',rear),('plataforma',new_plate),('bomba',pump),('Arduino',arduino)]:
 v=abs((new_base^solid).volume());assert v<1e-4,(name,v);checks[name]=v
for x,y in closure:
 diameter=8.5 if x==7.5 else 10
 ring=cyl(diameter-.04,.05,x,y,20.25)-cyl(3.44,.07,x,y,20.24)
 assert abs((new_base^ring).volume()-ring.volume())<1e-5
 assert abs((new_top^cyl(4.38,4.98,x,y,20.31)).volume())<1e-5
 assert abs((new_base^cyl(3.38,22,x,y,0)).volume())<1e-5
# Capture actual section through one closure post in both revisions.
section=box(10,25,-.1,6,14,32.1)
before=[(mesh(previous_base^section),np.array([145,184,165])),(mesh(new_top^section),np.array([163,187,205]))]
after=[(mesh((new_base-pads)^section),np.array([145,184,165])),(mesh(pads^section),np.array([219,169,78])),(mesh(new_top^section),np.array([163,187,205]))]
report=dict(revision='C054 PREVIA',componente='base',causa='Hueco axial nominal de1.3mm en cierre base-tapa',postes_inferiores_antes_z=19,postes_inferiores_ahora_z=20.3,extremo_columnas_tapa_z=20.3,contacto_nominal=True,taladros_e_insertos_sin_cambios=True,ejes=closure,intersecciones_mm3=checks,STL_generados=False,prueba_fisica=False)
(out/'Cambios_C054.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
im=Image.new('RGB',(1600,1050),'#f5f7fa');pixels=np.array(im);zbuf=np.full((1050,1600),-np.inf)
rsource=Path('work/preview_insertos_m3.py').read_text(encoding='utf8').split('def render(solids,view,origin,scale,cx,cy,clip):')[1].split('brass=')[0]
exec('def render(solids,view,origin,scale,cx,cy,clip):'+rsource)
render(before,[1,0,.06],np.array([10,32,16]),19,430,510,[100,190,760,870])
render(after,[1,0,.06],np.array([10,32,16]),19,1170,510,[840,190,1500,870])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
ink='#233b50'
d.text((45,28),'C054 | Cierre base-tapa: apoyos en contacto',font=b(35),fill=ink)
d.text((45,85),'Seccion real del modelo por un poste. Misma correccion en los cuatro apoyos.',font=f(26),fill='#53677a')
d.text((120,155),'ANTES: hueco nominal de 1,3 mm',font=b(26),fill=ink)
d.text((860,155),'PROPUESTA: apoyo prolongado 1,3 mm',font=b(26),fill=ink)
d.line([(800,160),(800,880)],fill='#d1dbe3',width=2)
d.text((60,910),'Dorado: material anadido a la base. Tapa, insertos y tornillos conservados.',font=f(26),fill=ink)
d.text((60,962),'Sin cruces en el modelo. Pendiente prueba fisica; solo previa, sin STL nuevos.',font=f(24),fill='#53677a')
im.save(out/'Previa_C054.png')
print((out/'Previa_C054.png').resolve());print(json.dumps(report,indent=2))
