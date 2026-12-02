from pathlib import Path
import json,hashlib,shutil,zipfile
ctx={};exec(compile(Path('work/previa_c051.py').read_text(encoding='utf8').split('\nim=Image.new')[0],'C051','exec'),ctx)
import trimesh
np=ctx['np'];m=ctx['m'];mesh=ctx['mesh'];cyl=ctx['cyl']
out=Path('outputs/Caja_DME_C051');dest=out/'STL_IMPRIMIR';dest.mkdir(parents=True,exist_ok=True)
specs=[('01_Base_C039.stl','new_base',0),('02_Tapa_C040.stl','new_top',180),('03_Frontal_C051.stl','frontpanel',90),('04_Trasera_C049.stl','rear',-90),('05_Plataforma_C039.stl','new_plate',180)]
verification={};transforms={};loaded={}
for name,key,angle in specs:
 solid=ctx[key] if key=='rear' else ctx[key].simplify(.001);ob=mesh(solid)
 t=trimesh.transformations.rotation_matrix(np.radians(angle),[1,0,0]);ob.apply_transform(t)
 shift=-ob.bounds[0];ob.apply_translation(shift);t[:3,3]+=shift
 path=dest/name;ob.export(path,file_type="stl_ascii" if key=="rear" else "stl")
 check=trimesh.load_mesh(path)
 if key!='rear':
  check.merge_vertices(digits_vertex=5);check.update_faces(check.nondegenerate_faces(height=1e-8));check.remove_unreferenced_vertices();check.export(path)
 check=trimesh.load_mesh(path)
 assert check.is_watertight and check.is_winding_consistent and check.volume>0,name
 assert len(solid.decompose())==1,name
 assert abs(check.volume-ob.volume)<.2,name
 verification[name]=dict(cerrada=True,normales_coherentes=True,componentes=1,dimensiones_mm=check.extents.tolist(),volumen_mm3=float(check.volume))
 transforms[name]=dict(montaje_a_impresion=t.tolist(),impresion_a_montaje=np.linalg.inv(t).tolist())
 check.apply_transform(np.linalg.inv(t));loaded[key]=m.Manifold(m.Mesh64(np.asarray(check.vertices,dtype=np.float64),np.asarray(check.faces,dtype=np.uint64)))
checks={}
for i,key in enumerate(loaded):
 for other in list(loaded)[i+1:]:
  v=abs((loaded[key]^loaded[other]).volume());assert v<.01,(key,other,v);checks[key+'/'+other]=v
 for other in ['pump','arduino']:
  v=abs((loaded[key]^ctx[other]).volume());assert v<.01,(key,other,v);checks[key+'/'+other]=v
orig=ctx['c']['orig'];probes=[]
seats=[('new_base',orig['mega_holes'],11,False),('new_base',ctx['c']['axes'],11,False),('new_top',orig['closure'],20.3,True),('frontpanel',[(10,-5),(133,-5)],3,True),('frontpanel',[(10,-5),(133,-5)],72,False),('rear',[(74,165),(127,165)],3,True),('rear',[(16,165),(71.5,165),(127,165)],72,False)]
for key,centres,entry,up in seats:
 for x,y in centres:
  v=abs((loaded[key]^cyl(4.38,4.98,x,y,entry+.01 if up else entry-4.99)).volume());assert v<.001,(key,x,y,v)
  probes.append(dict(pieza=key,xy=[x,y],entrada_z=entry,interferencia_mm3=v))
assert len(probes)==23
for sub in ['OPCIONAL_FLEXIBLE','REFERENCIAS_NO_IMPRIMIR']:
 shutil.copytree(Path('outputs/Caja_DME_C039')/sub,out/sub,dirs_exist_ok=True)
for path in Path('outputs/Caja_DME_C039').glob('Probeta*.stl'):shutil.copy2(path,out/path.name)
shutil.copy2('outputs/Caja_DME_C051_PREVIA/Previa_C051.png',out/'Previa_Frontal_C051.png')
shutil.copy2('outputs/Caja_DME_C049_PREVIA/Previa_C049.png',out/'Previa_Trasera_C049.png')
report=dict(paquete='C051',fecha='2026-11-24',exportacion=verification,intersecciones_STL_mm3=checks,insertos_sondeados=probes,tolerancia_simplificacion_mm=.001,cambios=ctx['report'],prueba_fisica=False)
report['cambios']['STL_generados']=True
(out/'Verificacion_C051.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
(out/'Transformaciones_C051.json').write_text(json.dumps(transforms,indent=2),encoding='utf8')
(out/'LEEME_C051.txt').write_text('''CAJA JBC MSE + FAE - PAQUETE C051 - 24/11/2026
Importar STL en milimetros al 100%. Una unidad de cada pieza en STL_IMPRIMIR.
Conjunto: 143 x 200 x 75 mm. Sin patas.

REVISIONES POR COMPONENTE
Base C039: oreja de bomba desplazada y apoyo correspondiente.
Tapa C040: incluye el taladro del tercer tornillo central superior trasero.
Frontal C051: canal perimetral relleno en toda su profundidad, cuatro postes
con cuello macizo a la pared, sin aletas laterales. LCD e interruptor conservados.
Trasera C049: cinco postes con cuello macizo a la pared, sin aletas laterales.
Dos agujeros superiores de 16 mm; USB 16 x 13 mm; redondo adyacente 11,4 mm
con borde inferior alineado al USB; pipote interior a media altura; agujero
pequeno de 1 mm eliminado. Nervios perifericos reducidos.
Plataforma C039: oreja desplazada, nervios inferiores y pasos para bridas.
La trasera conserva el relleno de C040: el relleno completo C051 corresponde
al frontal solicitado. Las versiones anteriores se conservan.

ORIENTACION
Base con exterior del fondo en cama. Tapa con techo exterior en cama.
Frontal y trasera con cara exterior en cama: dimensiones orientadas 143x75x20.
Plataforma con cara de apoyo de la bomba en cama, nervios hacia arriba.
Revisar soportes: el rebaje de cristal del frontal necesita apoyo al imprimir
con su cara exterior en cama. No es una garantia de impresion sin soportes.

TORNILLERIA
23 insertos M3, OD5 x L4 (ruthex RX-M3x5x4); alojamiento nominal 4,4 x5 mm.
6 Arduino, 4 apoyos de suspension, 4 cierre de caja, 4 frontal, 5 trasera.
4 tornillos M3x25 avellanados para cierre de caja.
9 tornillos M3x8 avellanados para frontal/trasera.
6 M3x5 para Arduino, comprobar profundidad real.
4 M3x20 cilindricos para suspension con casquillos METALICOS OD4/ID3,2/L14.
No imprimir casquillos metalicos. Muelles y gomas pendientes de ajuste fisico.
OPCIONAL_FLEXIBLE solo para material flexible adecuado, no PLA rigido.
REFERENCIAS_NO_IMPRIMIR contiene modelos de posicionamiento, no piezas utiles.

VERIFICACION Y LIMITES
Cinco STL exportados y reimportados: cerrados, normales coherentes y volumen
positivo. Ensamblaje revisado; 23 alojamientos de inserto sondeados.
Recorridos de montaje de ambos extremos comprobados en 81 posiciones.
Geometria simplificada con tolerancia 0,001 mm para limpiar triangulos diminutos.
Falta prueba fisica del encaje, bomba, cableado, LCD y vibracion/temperatura.
USB retranqueado unos 8,3 mm: comprobar carcasa del cable real.
LCD: el rebaje del cristal deja solo 1,25 mm al borde superior e inferior.
Bomba simplificada con 2 mm bajo nervios de techo en reposo; comprobar movimiento.
No modifica firmware Arduino ni LCD.
Las previas adjuntas llevan el texto 'sin STL' del momento de su aprobacion;
los archivos fabricables actuales estan en STL_IMPRIMIR.
''',encoding='utf8')
root=out/'FUENTES/proyecto';shutil.copytree('outputs/Caja_DME_C039/FUENTES/proyecto',root,dirs_exist_ok=True)
for file in ['work/previa_c051.py','work/entrega_c051.py']:
 target=root/file;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(file,target)
(out/'FUENTES/LEEME.txt').write_text('Python 3.12 con manifold3d3.5.5, trimesh, numpy y Pillow. Desde proyecto ejecutar work/entrega_c051.py. Las bibliotecas no estan incluidas. Se conservan fuentes heredadas necesarias.\n',encoding='utf8')
manifest=[]
for file in sorted(out.rglob('*')):
 if file.is_file() and file.name!='MANIFIESTO_SHA256.json':manifest.append(dict(archivo=file.relative_to(out).as_posix(),bytes=file.stat().st_size,sha256=hashlib.sha256(file.read_bytes()).hexdigest()))
(out/'MANIFIESTO_SHA256.json').write_text(json.dumps(dict(revision_paquete='C051',archivos=manifest),indent=2),encoding='utf8')
archive=out.with_suffix('.zip')
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as z:
 for file in sorted(out.rglob('*')):
  if file.is_file():z.write(file,file.relative_to(out.parent))
with zipfile.ZipFile(archive) as z:assert z.testzip() is None
print(archive.resolve());print(json.dumps(verification,indent=2));print('Insertos verificados:',len(probes))
