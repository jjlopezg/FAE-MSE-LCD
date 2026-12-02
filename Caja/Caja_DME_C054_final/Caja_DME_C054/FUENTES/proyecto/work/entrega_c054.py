from pathlib import Path
import sys,json,hashlib,shutil,zipfile
sys.path.insert(0,str(Path('work/cad_libs_c054').resolve()))
import manifold3d as m,numpy as np,trimesh
from PIL import Image,ImageDraw,ImageFont
# Load the approved model up to the closure checks; skip the preview rendering.
ctx={};source=Path('work/previa_c054.py').read_text(encoding='utf8').split('# Capture actual section')[0]
exec(compile(source,'C054_model','exec'),ctx)
mesh=ctx['mesh'];cyl=ctx['cyl'];out=Path('outputs/Caja_DME_C054');dest=out/'STL_IMPRIMIR';dest.mkdir(parents=True,exist_ok=True)
specs=[('01_Base_C054.stl','new_base',None),
 ('02_Tapa_C040.stl','new_top',Path('outputs/Caja_DME_C051/STL_IMPRIMIR/02_Tapa_C040.stl')),
 ('03_Frontal_C053.stl','frontpanel',Path('outputs/Frontal_Trasera_C053/Frontal_C053.stl')),
 ('04_Trasera_C052.stl','rear',Path('outputs/Frontal_Trasera_C053/Trasera_C052.stl')),
 ('05_Plataforma_C039.stl','new_plate',Path('outputs/Caja_DME_C051/STL_IMPRIMIR/05_Plataforma_C039.stl'))]
old_transforms=json.loads(Path('outputs/Caja_DME_C051/Transformaciones_C051.json').read_text())
panel_info=json.loads(Path('outputs/Frontal_Trasera_C053/Verificacion_C053.json').read_text())['componentes']
verification={};transforms={};loaded={}
for name,key,existing in specs:
 solid=ctx[key];ob=mesh(solid)
 assert ob.is_watertight and ob.is_winding_consistent and len(solid.decompose())==1,key
 if key=='frontpanel':t=np.array(panel_info['Frontal_C053.stl']['montaje_a_impresion'])
 elif key=='rear':t=np.array(panel_info['Trasera_C052.stl']['montaje_a_impresion'])
 elif key=='new_base':t=np.array(old_transforms['01_Base_C039.stl']['montaje_a_impresion'])
 else:t=np.array(old_transforms[existing.name]['montaje_a_impresion'])
 path=dest/name
 if existing is None:
  ob.apply_transform(t);ob.export(path,file_type='stl_ascii')
 else:shutil.copy2(existing,path)
 exported=trimesh.load_mesh(path)
 assert exported.is_watertight and exported.is_winding_consistent and exported.volume>0,name
 assert abs(exported.volume-solid.volume())<.2,(name,exported.volume,solid.volume())
 assert exported.bounds[0][2]>=-1e-7,name
 transforms[name]={'montaje_a_impresion':t.tolist(),'impresion_a_montaje':np.linalg.inv(t).tolist()}
 verification[name]={'cerrada':True,'normales_coherentes':True,'componentes':1,
  'dimensiones_mm':exported.extents.tolist(),'volumen_mm3':float(exported.volume),'identica_a_entrega_anterior':existing is not None}
 if existing:assert existing.read_bytes()==path.read_bytes(),name
 exported.apply_transform(np.linalg.inv(t))
 loaded[key]=m.Manifold(m.Mesh64(np.asarray(exported.vertices,dtype=np.float64),np.asarray(exported.faces,dtype=np.uint64)))
 assert loaded[key].status()==m.Error.NoError,(key,loaded[key].status())
checks={}
for i,key in enumerate(loaded):
 for other in list(loaded)[i+1:]:
  v=abs((loaded[key]^loaded[other]).volume());assert v<.01,(key,other,v);checks[key+'/'+other]=v
 for other in ['pump','arduino']:
  v=abs((loaded[key]^ctx[other]).volume());assert v<.01,(key,other,v);checks[key+'/'+other]=v
# Reopened STL: verify material at the new contact plane and clear fastener bores.
probes=[]
for x,y in ctx['closure']:
 diameter=8.5 if x==7.5 else 10
 ring=cyl(diameter-.04,.05,x,y,20.25)-cyl(3.44,.07,x,y,20.24)
 assert abs((loaded['new_base']^ring).volume()-ring.volume())<1e-5
 assert abs((loaded['new_base']^cyl(3.38,22,x,y,0)).volume())<1e-5
 assert abs((loaded['new_top']^cyl(4.38,4.98,x,y,20.31)).volume())<1e-5
 probes.append({'eje_xy':list([x,y]),'contacto_z':20.3,'paso_tornillo_libre':True,'inserto_tapa_libre':True})
for distance in [i/2 for i in range(81)]:
 for cap,dy in [('frontpanel',-distance),('rear',distance)]:
  moving=loaded[cap].translate((0,dy,0))
  for other in ['new_base','new_top','new_plate']:
   assert abs((moving^loaded[other]).volume())<.01,(cap,distance,other)
  for other in ['pump','arduino']:
   assert abs((moving^ctx[other]).volume())<.01,(cap,distance,other)
report={'paquete':'C054','fecha':'2026-11-25','componentes':verification,
 'cambio_base':'4 apoyos prolongados de Z19 a Z20.3; cierra hueco nominal1.3mm',
 'intersecciones_STL_mm3':checks,'cierre_y_taladros':probes,'montaje_paneles_81_posiciones':True,
 'rebaje_cristal_mm':1.3,'dimensiones_conjunto_mm':[143,200,75],'prueba_fisica':False}
(out/'Verificacion_C054.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
(out/'Transformaciones_C054.json').write_text(json.dumps(transforms,indent=2),encoding='utf8')
for sub in ['OPCIONAL_FLEXIBLE','REFERENCIAS_NO_IMPRIMIR']:
 shutil.copytree(Path('outputs/Caja_DME_C051')/sub,out/sub,dirs_exist_ok=True)
for p in Path('outputs/Caja_DME_C051').glob('Probeta*.stl'):shutil.copy2(p,out/p.name)
shutil.copy2('outputs/Caja_DME_C054_PREVIA/Previa_C054.png',out/'Previa_C054.png')
shutil.copy2('outputs/Caja_DME_C053_PREVIA/Previa_C053.png',out/'Previa_Paneles_C053.png')
(out/'LEEME_C054.txt').write_text('''CAJA JBC MSE + FAE — PAQUETE COMPLETO C054 — 25/11/2026
Conjunto143x200x75mm, sin patas. STL en mm; importar al100%, sin escalar.
Imprimir una unidad de cada archivo de STL_IMPRIMIR.

01 BaseC054: corrige el hueco axial de1.3mm observado en el cierre base-tapa.
Los cuatro apoyos inferiores llegan a Z20.3, conservando ejes y taladros.
02 TapaC040: sin cambios, con el tercer tornillo superior central trasero.
03 FrontalC053: sin cambios, rebaje de cristal1.3mm, asiento104.6x72.5mm;
ventana LCD, interruptor y postes unidos a paredes conservados.
04 TraseraC052: sin cambios, canal interior relleno por completo y cinco postes.
Dos agujeros superiores16mm, USB16x13mm, redondo adyacente11.4mm, teton solo interior
para tubo6mm interiores. No hay agujero auxiliar1mm.
05 PlataformaC039: sin cambios, oreja desplazada para dejar libre la bomba,
nervios por debajo y pasos para bridas.

ORIENTACION YA APLICADA
Base con exterior del fondo en cama; tapa con techo exterior en cama.
Frontal/trasera con cara exterior en cama; plataforma con apoyo de bomba en cama,
nervios arriba. Las caras de cama estan en Z0. Las tapas de extremo incluyen la
zona de encaje: su profundidad STL20mm no equivale a20mm extra de fondo montado.
Revisar soportes bajo el rebaje del cristal antes de imprimir el frontal.

TORNILLERIA / INSERTOS
23 insertosM3 OD5xL4, alojamiento nominal4.4x5mm:
6 Arduino +4 apoyos suspension +4 cierre caja +4 frontal +5 trasera.
4 tornillosM3x25 avellanados para cierre caja;9 M3x8 avellanados para paneles.
6 M3x5 para Arduino;4 M3x20 cilindricos para suspension, con casquillos METALICOS
OD4/ID3.2/L14. Son longitudes nominales: comprobar apriete/profundidad reales.
Probar el inserto comprado en la probeta antes de instalar en la caja.
Muelles y gomas pendientes de ajuste fisico. No imprimir el casquillo metalico.
OPCIONAL_FLEXIBLE solo para material flexible adecuado, no PLA rigido.
REFERENCIAS_NO_IMPRIMIR contiene bomba, Arduino y casquillo solo para comprobar.

VERIFICACION
Cinco STL reabiertos: mallas cerradas, normales coherentes y volumen positivo.
Intersecciones entre piezas y modelos de bomba/Arduino comprobadas. Cuatro apoyos
de cierre verificados en nueva cota, agujeros y alojamientos libres. Montaje de paneles
comprobado en81posiciones. Las cuatro piezas sin cambios son identicas a sus STL previos.
No garantiza el encaje fisico: comprobar tolerancias del material y de la impresora.
USB retranqueado unos8.3mm: comprobar carcasa del cable real.
Bomba modelada: comprobar recorrido de suspension y espacio real bajo el techo.
Los textos 'solo previa/sin STL' de las imagenes son historicos; los STL actuales estan
en STL_IMPRIMIR. No se modifica firmware Arduino ni LCD.
''',encoding='utf8')
# Self-contained model sources: preserve all preceding dependency scripts and new steps.
project=out/'FUENTES/proyecto';shutil.copytree('outputs/Caja_DME_C051/FUENTES/proyecto',project,dirs_exist_ok=True)
for name in ['previa_c053.py','previa_c054.py','entrega_paneles_c053.py','entrega_c054.py']:
 target=project/'work'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(Path('work')/name,target)
(out/'FUENTES/LEEME.txt').write_text('Python3.12: manifold3d3.5.5, trimesh5.2.1, numpy2.5.5 y Pillow. Bibliotecas no incluidas. Desde proyecto ejecutar work/entrega_c054.py. Los STL previos de C051 y panelesC053 se necesitan para conservar copias exactas; incluirlos desde los paquetes originales en outputs/ al reproducir.\n',encoding='utf8')
# Include exact immutable precursor STLs and metadata needed by the incremental exporter.
for relative in ['Caja_DME_C051/STL_IMPRIMIR/02_Tapa_C040.stl','Caja_DME_C051/STL_IMPRIMIR/05_Plataforma_C039.stl',
 'Caja_DME_C051/Transformaciones_C051.json','Frontal_Trasera_C053/Frontal_C053.stl','Frontal_Trasera_C053/Trasera_C052.stl','Frontal_Trasera_C053/Verificacion_C053.json',
 'Caja_DME_C054_PREVIA/Previa_C054.png','Caja_DME_C053_PREVIA/Previa_C053.png']:
 a=Path('outputs')/relative;target=project/'outputs'/relative;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(a,target)
shutil.copytree('outputs/Caja_DME_C051/OPCIONAL_FLEXIBLE',project/'outputs/Caja_DME_C051/OPCIONAL_FLEXIBLE',dirs_exist_ok=True)
shutil.copytree('outputs/Caja_DME_C051/REFERENCIAS_NO_IMPRIMIR',project/'outputs/Caja_DME_C051/REFERENCIAS_NO_IMPRIMIR',dirs_exist_ok=True)
manifest={'revision_paquete':'C054','componentes':{'base':'C054','tapa':'C040','frontal':'C053','trasera':'C052','plataforma':'C039'},
 'archivos':[{'archivo':p.relative_to(out).as_posix(),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in sorted(out.rglob('*')) if p.is_file() and p.name!='MANIFIESTO_SHA256.json']}
(out/'MANIFIESTO_SHA256.json').write_text(json.dumps(manifest,indent=2),encoding='utf8')
archive=out.with_suffix('.zip')
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
 for p in sorted(out.rglob('*')):
  if p.is_file():z.write(p,p.relative_to(out.parent))
with zipfile.ZipFile(archive) as z:
 assert z.testzip() is None
 for entry in manifest['archivos']:
  assert hashlib.sha256(z.read(out.name+'/'+entry['archivo'])).hexdigest()==entry['sha256']
print(archive.resolve());print(json.dumps(verification,indent=2));print('PASS mallas/volumen/intersecciones/apoyos/taladros/montaje/ZIP')
