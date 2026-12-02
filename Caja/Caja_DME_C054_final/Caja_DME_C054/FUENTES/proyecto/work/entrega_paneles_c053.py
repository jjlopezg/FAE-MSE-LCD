from pathlib import Path
import json,hashlib,zipfile
ctx={};exec(compile(Path('work/previa_c053.py').read_text(encoding='utf8').split('\nim=Image.new')[0],'C053','exec'),ctx)
import trimesh
np=ctx['np'];m=ctx['m'];mesh=ctx['mesh'];cyl=ctx['cyl']
out=Path('outputs/Frontal_Trasera_C053');out.mkdir(exist_ok=True)
verification={};loaded={}
for name,key,angle in [('Frontal_C053.stl','frontpanel',90),('Trasera_C052.stl','rear',-90)]:
 solid=ctx[key];ob=mesh(solid)
 assert ob.is_watertight and ob.is_winding_consistent and len(solid.decompose())==1
 t=trimesh.transformations.rotation_matrix(np.radians(angle),[1,0,0]);ob.apply_transform(t)
 shift=-ob.bounds[0];ob.apply_translation(shift);t[:3,3]+=shift
 path=out/name;ob.export(path,file_type='stl_ascii')
 check=trimesh.load_mesh(path)
 assert check.is_watertight and check.is_winding_consistent and check.volume>0,name
 assert abs(check.volume-ob.volume)<.2,name
 verification[name]=dict(cerrada=True,normales_coherentes=True,componentes=1,dimensiones_mm=check.extents.tolist(),volumen_mm3=float(check.volume),sha256=hashlib.sha256(path.read_bytes()).hexdigest(),montaje_a_impresion=t.tolist())
 check.apply_transform(np.linalg.inv(t));loaded[key]=m.Manifold(m.Mesh64(np.asarray(check.vertices,dtype=np.float64),np.asarray(check.faces,dtype=np.uint64)))
checks={}
for key,solid in loaded.items():
 for other in ['new_base','new_top','new_plate','pump','arduino']:
  v=abs((solid^ctx[other]).volume());assert v<.01,(key,other,v);checks[key+'/'+other]=v
assert abs((loaded['frontpanel']^loaded['rear']).volume())<.01
probes=[]
for key,centres,entry,up in [('frontpanel',[(10,-5),(133,-5)],3,True),('frontpanel',[(10,-5),(133,-5)],72,False),('rear',[(74,165),(127,165)],3,True),('rear',[(16,165),(71.5,165),(127,165)],72,False)]:
 for x,y in centres:
  v=abs((loaded[key]^cyl(4.38,4.98,x,y,entry+.01 if up else entry-4.99)).volume());assert v<.001
  probes.append(dict(pieza=key,xy=[x,y],entrada_z=entry,interferencia_mm3=v))
# Confirm seating plane: outer front at -20 and glass seat at -18.7 (1.3mm).
seat=ctx['rounded'](104.5,72.4,4.15).extrude(1.299).rotate((90,0,0)).translate((6.75,-18.701,1.3))
assert abs((loaded['frontpanel']^seat).volume())<.001
assert abs((loaded['frontpanel']^ctx['glass_deeper']).volume())<.001
(out/'Verificacion_C053.json').write_text(json.dumps(dict(entrega='C053',fecha='2026-11-24',componentes=verification,intersecciones_mm3=checks,alojamientos_insertos=probes,rebaje_cristal_mm=1.3,trasera_relleno_completo=True,prueba_fisica=False),ensure_ascii=False,indent=2),encoding='utf8')
(out/'LEEME.txt').write_text('''FRONTAL C053 + TRASERA C052 - 24/11/2026
Unidades: mm. Importar al 100%, sin escalar.
Dos STL, una unidad de cada pieza. Dimensiones orientadas: 143 x75 x20 mm.
Cara exterior en cama. STL ASCII para conservar precision de triangulacion.

Frontal C053: asiento del cristal de 1,3 mm de profundidad; ancho104,6 y alto72,5.
Conserva ventana LCD, interruptor, canal relleno y cuatro postes unidos a pared.
Trasera C052: canal perimetral relleno en toda su profundidad; cinco postes
con cuello macizo, sin aletas laterales. Puertos conservados de C049.
El cambio C053 afecta solo al frontal; la trasera mantiene su revision C052.

Compatibles con base C039, tapa C040 y plataforma C039 del paquete C051.
La tapa C040 incorpora el tercer taladro superior de la trasera.
9 insertos M3 OD5xL4: cuatro frontal, cinco trasera. Alojamiento4,4x5 mm.
9 tornillos M3x8 avellanados90 nominales: comprobar profundidad de apriete real.

Verificado: mallas cerradas y normales coherentes tras exportar y reabrir;
intersecciones con caja/componentes y nueve alojamientos de insertos comprobados.
Los recorridos de montaje se comprueban en la fuente en 81 posiciones.
Falta prueba fisica. Comprobar soportes bajo el rebaje del cristal al laminar.
Revisar el cable USB real: el conector permanece retranqueado unos8,3 mm.
No se incluyen base, tapa ni plataforma en esta entrega.
''',encoding='utf8')
for source in ['work/previa_c053.py','work/entrega_paneles_c053.py']:
 target=out/'FUENTES'/Path(source).name;target.parent.mkdir(exist_ok=True);target.write_bytes(Path(source).read_bytes())
(out/'FUENTES/LEEME.txt').write_text('Fuentes incrementales: usar junto a FUENTES/proyecto del paquete C051. Copiar estos scripts a work/ y ejecutar entrega_paneles_c053.py desde proyecto, con las mismas bibliotecas CAD.\n',encoding='utf8')
manifest=[dict(archivo=p.relative_to(out).as_posix(),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted(out.rglob('*')) if p.is_file() and p.name!='MANIFIESTO_SHA256.json']
(out/'MANIFIESTO_SHA256.json').write_text(json.dumps(manifest,indent=2),encoding='utf8')
with zipfile.ZipFile(out.with_suffix('.zip'),'w',zipfile.ZIP_DEFLATED) as z:
 for p in sorted(out.rglob('*')):
  if p.is_file():z.write(p,p.relative_to(out.parent))
with zipfile.ZipFile(out.with_suffix('.zip')) as z:assert z.testzip() is None
print(out.with_suffix('.zip').resolve());print(json.dumps(verification,indent=2))
