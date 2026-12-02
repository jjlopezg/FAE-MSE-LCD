from pathlib import Path
import sys,json,math
sys.path.insert(0,str(Path('work/cad_libs').resolve()))
import manifold3d as m
import trimesh
import numpy as np
from PIL import Image,ImageDraw,ImageFont

OUT=Path('work/Propuesta_insertos_M3');OUT.mkdir(parents=True,exist_ok=True);OUT.mkdir(exist_ok=True)
P=dict(ancho=143,fondo=180,frontal_visible=40,fondo_conjunto=220,
       solape_oculto=10,altura_bandeja=22,suelo=3,pared=3,radio_exterior=6,
       patas_integradas=False,altura_interior_total_objetivo=74,
       cota_interior_techo_futuro=77,techo_propuesto=3,
       altura_exterior_conjunto_prevista=80,
       altura_util_actual_bandeja=19,altura_util_reservada_superior=50,
       altura_reborde_sobre_junta=3,espesor_reborde=1.6,
       altura_total_STL_base=25,altura_nervios_fondo=3,ancho_nervios_fondo=2,
       mega_pcb_inferior_z=11,mega_separador_altura=8,mega_piloto_diametro=2.6,
       tubo_interior_confirmado=6,teton_paso=4,teton_exterior_maximo=6.4,
       teton_centro_x=123,teton_centro_z=13,teton_extension_trasera=12)
(OUT/'Parametros_C024.json').write_text(json.dumps(P,indent=2),encoding='utf8')

def rounded(w,l,r):
    pts=[]
    for cx,cy in [(r,r),(w-r,r),(w-r,l-r),(r,l-r)]:
        for i in range(32):
            a=2*math.pi*i/32;pts.append([cx+r*math.cos(a),cy+r*math.sin(a)])
    return m.CrossSection.hull_points(pts)

def cyl(d,h,x=0,y=0,z=0):
    return m.Manifold.cylinder(h,d/2,circular_segments=96).translate((x,y,z))

def slot(x,y,length=28,width=3.6):
    pts=[]
    for yy in [y-(length-width)/2,y+(length-width)/2]:
        for i in range(32):
            a=2*math.pi*i/32;pts.append([x+width/2*math.cos(a),yy+width/2*math.sin(a)])
    return m.CrossSection.hull_points(pts).extrude(5).translate((0,0,-1))

# Main body 180 mm, separate front projects 40 mm; ports remain on rear wall.
outline=rounded(143,180,6)+m.CrossSection.hull_points([[0,0],[143,0],[143,6],[0,6]])
# Same R6 cross-section as front, continued along the whole body.
external_xz=rounded(143,80,6).extrude(180).rotate((90,0,0)).translate((0,180,0))
# Offset R3 inner corners maintain a nominal 3 mm shell at rounded edges.
internal_xz=rounded(137,74,3).extrude(182).rotate((90,0,0)).translate((3,181,3))
outer=outline.extrude(22)^external_xz
inner=rounded(137,174,3).extrude(25).translate((3,3,3))^internal_xz
body=(outer-inner)-m.Manifold.cube((137,7,30)).translate((3,-1,3))
# Flat underside: no integral feet, shoulders or foot holes.
rails=[m.Manifold.cube((1.5,156,2)).translate((x,12,18)) for x in [3,138.5]]
bosses=[(10,32),(133,32),(7.5,158),(133,158)]
posts=[cyl(8 if x==7.5 else 10,19,x,y) for x,y in bosses]
webs=[m.Manifold.cube((9,2.4,9)).translate((3 if x<74 else 131,y-1.2,3)) for x,y in bosses]
# Continuous U-shaped male rim. Nominal shell seam stays at z=22;
# only the locating rim rises to z=25, inside the future upper shell.
rim_profile=outline.offset(-1.5)-outline.offset(-3.1)
rim= rim_profile.extrude(5).translate((0,0,20))
rim=rim-m.Manifold.cube((160,13,30)).translate((-6,-1,0))
# Flat-bottom stiffeners: 2 longitudinal and 2 transverse ribs.
floor_ribs=[m.Manifold.cube((2,144,3)).translate((x,22,3)) for x in [33,108]]
floor_ribs += [m.Manifold.cube((113,2,3)).translate((15,y,3)) for y in [77,121]]
# Two triangular buttresses per post, joined to post and floor.
triangle=m.CrossSection.hull_points([[0,0],[12,0],[0,12]]).extrude(2.4).rotate((90,0,0))
gussets=[]
for x,y in bosses:
    gussets.append(triangle.rotate((0,0,90)).translate((x-1.2,y+4,3)))
    # Front pillars: both buttresses face rearwards, clear of the front insertion.
    if y==32:
        gussets.append(triangle.rotate((0,0,90)).translate((x+1.2,y+4,3)))
    else:
        gussets.append(triangle.rotate((0,0,-90)).translate((x+1.2,y-4,3)))
body=m.Manifold.batch_boolean([body,rim]+rails+posts+webs+floor_ribs+gussets,m.OpType.Add)
# Female grooves and floor rebate: front slides from y<0 towards the rear.
cuts=[m.Manifold.cube((1.7,10.3,10.3)).translate((x,0,5)) for x in [1.8,139.5]]
cuts += [m.Manifold.cube((135,10.3,1.6)).translate((4,0,1.5))]
# Two vertical M3 clearance holes secure the overlapping bottom tongue.
cuts += [cyl(3.4,5,x,5,-1) for x in [16,127]]
cuts += [cyl(3.4,24,x,y,-1) for x,y in bosses]
slots=[(x,152) for x in [56,68,80,92]]
cuts += [slot(x,y,20,3.6) for x,y in slots]
cuts += [m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0)) for x,y in bosses]
body=m.Manifold.batch_boolean([body]+cuts,m.OpType.Subtract)

# Arduino mounting pattern extracted from the official Eagle Rev3e board.
mega_data=json.loads(Path('work/arduino_cad/Patron_Mega_C009.json').read_text())
mega_holes=[[13+h['y'],173.4-h['x']] for h in mega_data['agujeros_eagle']]
standoffs=[cyl(8,8,x,y,3) for x,y in mega_holes]
body=m.Manifold.batch_boolean([body]+standoffs,m.OpType.Add)
# Blind pilot holes: 6 mm engagement, 2 mm uncut at foot of each separator.
body=m.Manifold.batch_boolean([body]+[cyl(4,4.1,x,y,7) for x,y in mega_holes],m.OpType.Subtract)
# USB-B window; upper edge crosses the 22 mm shell seam and opens at the rim.
usb_window=m.Manifold.cube((17,7,15)).translate((42.6,175,11.5))
body=body-usb_window

def axis_y(d,h,y0,d_top=None):
    return m.Manifold.cylinder(h,d/2,(d if d_top is None else d_top)/2,circular_segments=96).rotate((-90,0,0)).translate((123,y0,13))
# Integrated rear hose union, for flexible hose with confirmed 6 mm inner diameter.
# External collar and barb, plus an internal stub of the same hose size.
nipple=axis_y(12,2.5,179.5)
nipple=nipple+axis_y(6,8,181.5)+axis_y(6.4,2.5,189.5,5.6)+axis_y(6.4,2,186,6)
nipple=nipple+axis_y(6,7,170)+axis_y(5.6,2.5,168,6.4)+axis_y(6.4,2,172.5,6)
body=body+nipple
body=body-axis_y(4,27,167)

# Panel connector thread read approximately 12 mm from supplied caliper photo.
connector_axis=[87.5,180,13]
connector_cut=m.Manifold.cylinder(8,6.2,circular_segments=128).rotate((-90,0,0)).translate((87.5,175,13))
body=body-connector_cut
assert (body^m.Manifold.cylinder(8,6.1,circular_segments=96).rotate((-90,0,0)).translate((87.5,175,13))).volume()<1e-6
P.update(conector_diametro_estimado_foto=12,conector_agujero=12.4,conector_centro=connector_axis,diametro_pendiente_prueba=True)
# Board reference with hole coordinates and outline taken from Eagle.
# Z sizes for PCB/components are practical envelopes, to be checked on user's board.
eagle_outline=[[-.0256,.9872],[-.0256,52.3272],[.9744,53.3272],[97.5104,53.3272],
               [99.0344,51.8032],[99.0344,40.3732],[101.5744,37.8332],
               [101.5744,5.0672],[99.0344,2.5272],[99.0344,.9872],
               [98.0344,-.0128],[.9744,-.0128]]
outline_xy=[[13+y,173.4-x] for x,y in eagle_outline]
pcb=m.CrossSection([outline_xy[::-1]]).extrude(1.6).translate((0,0,11))
pcb=m.Manifold.batch_boolean([pcb]+[cyl(3.2,4,x,y,10) for x,y in mega_holes],m.OpType.Subtract)
usb_ref=m.Manifold.cube((11.8,15.75,10.9)).translate((45.2,163.99,12.6))
jack_ref=m.Manifold.cube((9,14,11)).translate((16.9,160.9,12.6))
headers=[m.Manifold.cube((2.5,77,8.5)).translate((x,74,12.6)) for x in [14.4,62.5]]
chip_ref=m.Manifold.cube((14,14,2)).translate((33,113,12.6))
mega_reference=m.Manifold.batch_boolean([pcb,usb_ref,jack_ref,chip_ref]+headers,m.OpType.Add)
assert pcb.volume()>8000 and len(mega_reference.decompose())==1
pcb_clearance=(body^pcb).volume()
connector_clearance=(body^(usb_ref+jack_ref)).volume()
assert pcb_clearance<1e-5,('PCB interference',pcb_clearance)
assert connector_clearance<1e-5,('Connector interference',connector_clearance)
assert (body^axis_y(3.8,26,167.5)).volume()<1e-6

# Full-height front cap: 60 mm clear internal height + 3 mm floor/roof.
# Front extends y=-40..-0.3; concealed continuous male frame reaches y=10.
front=rounded(143,80,6).extrude(39.7).rotate((90,0,0)).translate((0,-.3,0))
front=front-m.Manifold.cube((137,39,74)).translate((3,-37,3))
# Perimeter frame, 0.3 mm clearance to nominal inner walls. Thickness 1.6 mm.
frame_profile=rounded(136.4,73.4,2.7).translate((3.3,3.3))-rounded(133.2,70.2,1.1).translate((4.9,4.9))
frame=frame_profile.extrude(12).rotate((90,0,0)).translate((0,10,0))
# Short shoulder joins the recessed frame to all four walls of the front cap.
shoulder_profile=m.CrossSection.square((143,80))-m.CrossSection.square((133.2,70.2)).translate((4.9,4.9))
shoulder=shoulder_profile.extrude(1.7).rotate((90,0,0)).translate((0,-.3,0))
tongue=m.Manifold.cube((134.4,10.8,1.2)).translate((4.3,-.8,1.65))
tabs=[m.Manifold.cube((1.1,10.8,9.7)).translate((x,-.8,5.3)) for x in [2.1,139.8]]
front=m.Manifold.batch_boolean([front,frame,shoulder,tongue]+tabs,m.OpType.Add)
front=m.Manifold.batch_boolean([front]+[cyl(3.4,5,x,5,-1) for x in [16,127]],m.OpType.Subtract)
# No rear step: body and full perimeter front fit are both 75 mm high.
# User-measured glass:104x72x1; opening/module86x60. 0.2 mm clearance per edge.
lcd_rebate=rounded(104.6,72.5,4.2).extrude(1.01).rotate((90,0,0)).translate((6.7,-39,3.75))
lcd_opening=m.Manifold.cube((88.4,5,60.4)).translate((15.8,-41,9.8))
# Rocker body18.7 +/-0.26 x12.2 +/-0.22; this is a trial cutout, not a maker-specified panel cutout.
switch_opening=m.Manifold.cube((12.7,5,19.2)).translate((118.15,-41,27.9))
# Local 1.5 mm panel thickness around the snap body; keep the front bezel supported.
switch_relief=m.Manifold.cube((18,2,24)).translate((115.5,-38.5,25.5))
# Rear pad restores 1.5 mm of panel behind the 2 mm external recess.
switch_pad=m.Manifold.cube((21.5,.6,27.6)).translate((113.75,-37.1,23.7))
front=front+switch_pad
switch_rebate=rounded(15.5,21.6,.5).extrude(2.01).rotate((90,0,0)).translate((116.75,-38,26.7))
front=m.Manifold.batch_boolean([front,lcd_rebate,lcd_opening,switch_opening,switch_rebate],m.OpType.Subtract)
# Remove only the ten small LCD ribs. Retain peripheral wall ribs.
lcd_ribs=[]
lcd_module_clearance=m.Manifold.cube((88.4,20,60.4)).translate((15.8,-41,9.8))
front=front-lcd_module_clearance
assert (front^lcd_module_clearance).volume()<1e-5
P.update(frontal_altura_exterior=80,frontal_encaje_perimetral=10,frontal_holgura_por_lado=.3,frontal_espesor_marco=1.6,
 cristal_mm=[104.2,72.1,1],rebaje_lcd_mm=[104.6,72.5,1],ventana_lcd_mm=[88.4,60.4],ampliacion_ventana_solo_derecha=2,radio_cristal_estimado=4,radio_rebaje=4.2,radio_pendiente_prueba=True,
 lcd_centro_xz=[59,40],interruptor_centro_xz=[124.5,37.5],hueco_interruptor_mm=[12.7,19.2],
 espesor_local_panel_interruptor=1.5,altura_cuerpo=75)
(OUT/'Parametros_C024.json').write_text(json.dumps(P,indent=2),encoding='utf8')
# Positive overlap would mean the male/female fit is invalid.
# Relieve only the forward tips of the front post gussets for the new lower frame.
body=body-m.Manifold.cube((137,10.3,2.2)).translate((3,0,3))
# Front fastening: solid base pads replace the thin floor rebate at the screws.
front_axes=[(16,5),(127,5)]
body=m.Manifold.batch_boolean([body]+[cyl(10,3,x,y,0) for x,y in front_axes],m.OpType.Add)
# Open the tongue relief towards its rear edge so raised base pads do not block sliding.
front=m.Manifold.batch_boolean([front]+[cyl(10.6,3.15,x,y,0) for x,y in front_axes]+[m.Manifold.cube((10.6,10,3.15)).translate((x-5.3,y,0)) for x,y in front_axes],m.OpType.Subtract)
# Two blind receiving bosses, tied to the existing bottom perimeter frame.
front=m.Manifold.batch_boolean([front]+[cyl(10,9.3,x,y,3) for x,y in front_axes],m.OpType.Add)
front=m.Manifold.batch_boolean([front]+[cyl(4,6.71,x,y,2.99) for x,y in front_axes],m.OpType.Subtract)
body=m.Manifold.batch_boolean([body]+[cyl(3.4,5,x,y,-1) for x,y in front_axes]+[m.Manifold.cylinder(1.5,3.2,1.7,circular_segments=96).translate((x,y,0)) for x,y in front_axes],m.OpType.Subtract)
front=front^(rounded(143,80,6).extrude(52).rotate((90,0,0)).translate((0,11,0)))
assert (body^front).volume()<1e-6
# Upper shell completes the body at the same 75 mm exterior height as front.
upper=outline.extrude(58).translate((0,0,22))^external_xz
upper=upper-(rounded(137,174,3).extrude(56).translate((3,3,21))^internal_xz)
upper=upper-m.Manifold.cube((137,7,56)).translate((3,-1,21))
# Female U seat: clearance 0.3 mm to each side and above the base locating rim.
seat=(outline.offset(-1.2)-outline.offset(-3.4)).extrude(4.3).translate((0,0,21))
upper=upper-seat
upper=upper-usb_window
# Four upper receiving columns align with the four base clearance bores.
# Ends at20.3 leave1.3 mm axial clearance above the lower posts ending at19.
columns=[cyl(8 if x==7.5 else 10,56.7,x,y,20.3) for x,y in bosses]
column_webs=[m.Manifold.cube((x-2.5 if x<74 else 140.5-x,2.4,51.6)).translate((2.5 if x<74 else x,y-1.2,25.4)) for x,y in bosses]
upper=m.Manifold.batch_boolean([upper]+columns+column_webs,m.OpType.Add)
upper=m.Manifold.batch_boolean([upper]+[cyl(4,6.71,x,y,20.29) for x,y in bosses],m.OpType.Subtract)
assert (upper^pcb).volume()<1e-5
assert (upper^(usb_ref+jack_ref)).volume()<1e-5
# Verify the full screw shanks are clear through the base, and pilot axes are clear.
for x,y in bosses:
 assert (body^cyl(3.2,21,x,y,-.1)).volume()<1e-5
 assert (upper^cyl(2.4,6.5,x,y,20.4)).volume()<1e-5
for x,y in front_axes:
 assert (body^cyl(3.2,3.2,x,y,-.1)).volume()<1e-5
 assert (front^cyl(2.4,6.1,x,y,3.4)).volume()<1e-5
assert (front^lcd_module_clearance).volume()<1e-5
P.update(lcd_refuerzos_superiores=0,lcd_refuerzos_inferiores=0,lcd_nervio_espesor=2.4,lcd_nervio_fondo=4.8,lcd_nervio_altura=4.4,lcd_paso_modulo=[88.4,60.4],postes_delanteros_y=32,bisel_continuo=False)
P.update(cierre_tapa_ejes=bosses,cierre_frontal_ejes=front_axes,pasantes=3.4,pilotos=2.6,tornillos_tapa="4x M3x30 cabeza avellanada DIN7991",tornillos_frontal="2x M3x10 cabeza avellanada DIN7991",asiento_cabeza_tapa=[6.4,1.5],asiento_cabeza_frontal=[6.4,1.5])
assert len(upper.decompose())==1
assert (upper^body).volume()<1e-5
assert (upper^front).volume()<1e-5
sweep_clear=[]
for offset in [i/2 for i in range(-80,1)]:
    moving_front=front.translate((0,offset,0))
    vb=max(0.0,(body^moving_front).volume())
    vu=max(0.0,(upper^moving_front).volume())
    assert vb<1e-5 and vu<1e-5,(offset,vb,vu)
    sweep_clear.append(dict(desplazamiento_y=offset,base_mm3=vb,tapa_mm3=vu))
P.update(radio_bordes_cuerpo=6,radio_interior_bordes=3,radio_marco_exterior=2.7,radio_marco_interior=1.1,altura_exterior_cuerpo=80,altura_interior_cuerpo=74,tapa_desde_z=22,tapa_espesor=3,escalon_frontal=False)
(OUT/'Parametros_C024.json').write_text(json.dumps(P,indent=2),encoding='utf8')
# Floor underside remains at z=0 for flat printing.

def mesh(manifold):
    raw=manifold.to_mesh64()
    obj=trimesh.Trimesh(np.asarray(raw.vert_properties)[:,:3],np.asarray(raw.tri_verts),process=False)
    obj.merge_vertices(digits_vertex=7)
    obj.update_faces(obj.nondegenerate_faces(height=1e-12))
    obj.remove_unreferenced_vertices()
    return obj


blue=np.array([55,136,195]);green=np.array([50,172,110]);metal=np.array([171,182,191]);gold=np.array([219,171,59])
# Outline follows the broad pump head, the bracket and the narrower motor tail.
profile=m.CrossSection.square((95,42)).translate((27,5))
profile=profile+m.CrossSection.square((35,85)).translate((84,36))
profile=profile+m.CrossSection.square((42,23)).translate((53,37))
axes=[(23,18),(127,18),(83,124),(127,109)]
# Broad integral lobes: circular screw seat merged deeply into the plate with no narrow neck.
roots=[[(27,7),(40,7),(40,29),(27,29)],
       [(109,7),(122,7),(122,29),(109,29)],
       [(84,109),(95,109),(95,121),(84,121)],
       [(109,98),(119,98),(119,120),(109,120)]]
for (x,y),root in zip(axes,roots):
    circle=[[x+6.5*math.cos(t),y+6.5*math.sin(t)] for t in np.linspace(0,2*math.pi,64,endpoint=False)]
    profile=profile+m.CrossSection.hull_points(root+circle)
plate=profile.extrude(3).translate((0,0,20))
plate=m.Manifold.batch_boolean([plate]+[cyl(6.4,6,x,y,19) for x,y in axes],m.OpType.Subtract)
pump_mesh=trimesh.load_mesh('outputs/Bomba_VN_C4_M002/Bomba_VN_C4_M002_acostada_89x110x44.stl')
pump_mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi,[1,0,0]))
pump_mesh.apply_translation((30,118,67))
pump=m.Manifold(m.Mesh(np.asarray(pump_mesh.vertices,dtype=np.float32),np.asarray(pump_mesh.faces,dtype=np.uint32)))
assert (plate^mega_reference).volume()<1e-5
assert (plate^body).volume()<1e-5
assert (pump^mega_reference).volume()<1e-4
assert (pump^body).volume()<1e-4
assert (pump^upper).volume()<1e-4
assert (plate^upper).volume()<1e-5
supports=[];retainers=[];springs=[];mounts=[];pedestals=[]
# Integral solid bosses with three substantial gussets each. Avoid front insertion and PCB.
for index,(x,y) in enumerate(axes):
    mount=cyl(14,8,x,y,3)
    angles=[0,90,180] if y==18 else [0,90,270]
    tri=m.CrossSection.hull_points([[0,0],[17,0],[0,8]]).extrude(3).rotate((90,0,0))
    for angle in angles:
        mount=mount+tri.translate((0,1.5,0)).rotate((0,0,angle)).translate((x,y,3))
    mount=(mount-cyl(4,6.8,x,y,4.3))^external_xz^outline.extrude(80)
    assert (mount^mega_reference).volume()<1e-5
    assert (mount^front).volume()<1e-5
    mounts.append(mount)
    supports.append((mesh(mount),np.array([80,131,174])))
    supports.append((mesh(cyl(5.8,1,x,y,11)),green))
    supports.append((mesh(cyl(5.8,1,x,y,19)),green))
    retainers.append((mesh(cyl(1.4,25,x,y,4)),metal))
    retainers.append((mesh(cyl(3.2,2,x,y,28)),metal))
    ob=trimesh.creation.annulus(r_min=1.7,r_max=3.8,height=4,sections=32);ob.apply_translation((x,y,21.5));retainers.append((ob,green))
    points=[np.array([x+4.1*math.cos(t),y+4.1*math.sin(t),12+7*t/(8*math.pi)]) for t in np.linspace(0,8*math.pi,88)]
    for a,b in zip(points[:-1],points[1:]):
        v=b-a;ob=trimesh.creation.cylinder(radius=.52,height=np.linalg.norm(v),sections=8)
        ob.apply_transform(trimesh.geometry.align_vectors([0,0,1],v));ob.apply_translation((a+b)/2);springs.append((ob,gold))
# Reference check for bosses/screw clearance to the board: moving plate still requires test.
for x,y in axes:
 assert (cyl(6,21,x,y,3)^mega_reference).volume()<1e-4
report={'solo_propuesta':True,'altura_caja':80,'bomba_posicion_modelo':[30,8,23],'plataforma_cota_z':[20,23],'postes_diametro':14,'postes_altura':8,'nervios_por_poste':3,'nervio_espesor':3,'orejetas_union_ancha':True,'radio_exterior_orejeta':6.5,
 'bomba_altura_maxima':float(pump_mesh.bounds[1,2]),'interior_techo':77,'apoyos_xy':axes,
 'interferencia_plataforma_Arduino':(plate^mega_reference).volume(),
 'interferencia_bomba_Arduino':(pump^mega_reference).volume(),
 'interferencia_bomba_caja':(pump^body).volume(),
 'pendientes':['peso y muelles','medidas reales bomba/anclajes','tubos/cables','movimiento y tolerancias']}
(OUT/'Comprobacion_propuesta.json').write_text(json.dumps(report,indent=2),encoding='utf8')

wall_ribs=[]
for x in [22,46,71.5,97,121]:
 for points in [[[-37.3,2.8],[-31.1,2.8],[-37.3,7.2]],
                [[-37.3,77.2],[-31.1,77.2],[-37.3,72.8]]]:
  wall_ribs.append(m.CrossSection.hull_points(points).extrude(2.4).rotate((90,0,90)).translate((x-1.2,0,0)))
for z in [18,37.5,57]:
 for points in [[[2.8,-37.3],[9,-37.3],[2.8,-31.1]],
                [[140.2,-37.3],[134,-37.3],[140.2,-31.1]]]:
  wall_ribs.append(m.CrossSection.hull_points(points).extrude(2.4).translate((0,0,z-1.2)))
for rib in wall_ribs: assert (rib^lcd_module_clearance).volume()<1e-6

front=m.Manifold.batch_boolean([front]+wall_ribs,m.OpType.Add)
base=m.Manifold.batch_boolean([body]+mounts,m.OpType.Add)
# Recut blind receivers after union to the floor, leaving 0.5 mm at the boss foot.
base=m.Manifold.batch_boolean([base]+[cyl(4,6.8,x,y,4.3) for x,y in axes],m.OpType.Subtract)
# Pump bracket slots based on the M002 reference, 20 mm centre spacing.
# The absolute location is provisional until checked against the physical pump.
for x in [64,84]:plate=plate-slot(x,51,12,3.4).translate((0,0,19))
# Optional flexible parts. These are not to be printed in rigid enclosure material.
grommet=cyl(12,1,0,0,0)+cyl(6,3.4,0,0,.8)+cyl(9,1,0,0,4)
grommet=grommet-cyl(4.4,7,0,0,-1)
seat_rubber=(cyl(12,1,0,0,0)+(cyl(12,1,0,0,1)-cyl(10,2,0,0,.9)))-cyl(4.4,4,0,0,-1)
# One optional coupon tests spring receiver pilot and platform/grommet aperture.
coupon=m.Manifold.cube((35,20,3))+cyl(14,8,10,10,3)
coupon=coupon-cyl(2.6,8,10,10,3.5)-cyl(6.4,5,26,10,-1)
# Check original closures and unobstructed front insertion after adding the robust feet.
for x,y in bosses:
 assert (base^cyl(3.2,21,x,y,-.1)).volume()<1e-5
for x,y in front_axes:
 assert (base^cyl(3.2,3.2,x,y,-.1)).volume()<1e-5
for offset in [i/2 for i in range(-80,1)]:
 moving=front.translate((0,offset,0))
 assert abs((base^moving).volume())<1e-5
 assert abs((upper^moving).volume())<1e-5
assert abs((base^upper).volume())<1e-5
assert (base^mega_reference).volume()<1e-5
assert (plate^mega_reference).volume()<1e-5
assert (base^plate).volume()<1e-5
assert (pump^plate).volume()<1e-4
assert (base^pump).volume()<1e-4
# Sample nominal suspension motion, without attempting a dynamic spring calculation.
motion=[]
for dx,dy,dz in [(0,0,-1),(0,0,1),(-.5,0,0),(.5,0,0),(0,-.5,0),(0,.5,0)]:
 moved=plate.translate((dx,dy,dz))+pump.translate((dx,dy,dz))
 for other in [base,upper,front,mega_reference]:assert (moved^other).volume()<1e-4
 motion.append([dx,dy,dz])
P.update(revision='C024',fecha='2026-11-22',altura_caja=80,altura_interior_caja=74,
 postes_bomba_ejes=axes,poste_bomba_diametro=14,poste_bomba_altura=8,nervios_por_poste=3,nervio_grosor=3,
 plataforma_z_montaje=20,plataforma_espesor=3,orificio_pasamuros_goma=6.4,
 casquillo_metalico=dict(cantidad=4,diametro_exterior=4,diametro_interior=3.2,longitud=14),
 tornillos_plataforma='4x M3x20 cabeza cilindrica, nominal sin arandela adicional',
 pasamuros_goma=dict(cantidad=4,agujero=4.4,cuello=6,ala_superior=9,ala_inferior=12,altura=5),
 muelles=dict(cantidad=4,diametro_exterior_orientativo=9.3,altura_montada_nominal=7,rigidez='PENDIENTE peso/RPM'),
 anclajes_bomba=dict(ejes_xy=[[64,51],[84,51]],ranuras=[3.4,12],pitch=20,posicion_absoluta='PROVISIONAL referencia M002'),
 frontal_nervios_paredes=len(wall_ribs),frontal_nervios_LCD=len(lcd_ribs),
 cambios_desde_previa='Pasos de goma6,4 y separadores metalicos14 para retencion sin bloquear suspension; ranuras bracket provisionales')
(OUT/'Parametros_C024.json').write_text(json.dumps(P,indent=2),encoding='utf8')

assert (cyl(5.5,3,83,124,25)^pump).volume()<1e-5
P.update(altura_util_reservada_superior=55,lcd_nervio_altura_superior=9.4,lcd_nervio_altura_inferior=4.4,
 recorte_lateral_Arduino_mm=5,apoyo_movido_desde=[75,109],apoyo_movido_hasta=[83,124],compatibilidad='Frontal y tapa C023; gomas y casquillos C023 conservados')
(OUT/'Parametros_C024.json').write_text(json.dumps(P,indent=2),encoding='utf8')



upper_axes=[(16,5),(127,5)]
top_bosses=[];braces=[];bottom_bosses=[];bottom_braces=[]
for x,y in upper_axes:
    boss=cyl(10,9.3,x,y,67.7)
    boss=boss-cyl(4,6.8,x,y,70.3)
    top_bosses.append(boss)
    lower=cyl(10,9.3,x,y,3)-cyl(4,6.8,x,y,2.9)
    bottom_bosses.append(lower)
    for dx in [-3.5,1.1]:
        tri=m.CrossSection.hull_points([[-1,76.6],[10,76.6],[5,67.7]]).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0))
        braces.append(tri)
        lower_tri=m.CrossSection.hull_points([[-1,3.4],[10,3.4],[5,12.3]]).extrude(2.4).rotate((90,0,90)).translate((x+dx,0,0))
        bottom_braces.append(lower_tri)
front_new=m.Manifold.batch_boolean([front]+top_bosses+braces+bottom_bosses+bottom_braces,m.OpType.Add)
front_new=m.Manifold.batch_boolean([front_new]+[cyl(4,6.8,x,y,70.3) for x,y in upper_axes]+[cyl(4,6.8,x,y,2.9) for x,y in upper_axes],m.OpType.Subtract)
holes=[cyl(3.4,5,x,y,76.8) for x,y in upper_axes]
sinks=[m.Manifold.cylinder(1.5,1.7,3.2,circular_segments=96).translate((x,y,78.5)) for x,y in upper_axes]
top_new=m.Manifold.batch_boolean([upper]+holes+sinks,m.OpType.Subtract)
assert len(front_new.decompose())==1 and len(top_new.decompose())==1
assert abs((front_new^top_new).volume())<1e-5
for dlt in [i/2 for i in range(-80,1)]:
    moving=front_new.translate((0,dlt,0))
    assert abs((moving^top_new).volume())<1e-5
    assert abs((moving^base).volume())<1e-5

# Long inserts: M3, OD4.6, length5.7; short Arduino inserts length3.
assert abs((front_new^base).volume())<1e-5
assert (base^mega_reference).volume()<1e-5
assert (top_new^mega_reference).volume()<1e-5
insert_details={'largos':{'cantidad':12,'rosca':'M3','diametro_exterior':4.6,'longitud':5.7,'agujero':4,'profundidad':6.7},
'cortos':{'cantidad':6,'rosca':'M3','diametro_exterior':4.6,'longitud':3,'agujero':4,'profundidad':4},
'postes_Arduino':8,'columna_estrecha_cierre':8,
'herrajes_nominales':{'frontal':'4x M3x8 avellanados','cierre_caja':'4x M3x25 avellanados','plataforma':'4x M3x20 cilindricos + separador14','Arduino':'6x M3x5, comprobar arandelas y PCB'},
'plataforma':'conservada C024; sin insertos','validacion_fisica':False}
(OUT/'Ajustes_insertos_M3.json').write_text(json.dumps(insert_details,indent=2),encoding='utf8')
# Render two CAD views from actual reference geometry, no manufacturing exports.
im=Image.new('RGB',(1900,1180),'#f5f6f8');pixels=np.array(im);zbuf=np.full((1180,1900),-np.inf)
def render(solids,view,origin,scale,cx,cy,clip):
 view=np.array(view,dtype=float);view/=np.linalg.norm(view)
 right=np.cross([0,0,1],view);right/=np.linalg.norm(right);up=np.cross(view,right)
 for ob,col in solids:
  for face in ob.faces:
   v=ob.vertices[face];n=np.cross(v[1]-v[0],v[2]-v[0]);nn=np.linalg.norm(n)
   if nn<1e-10:continue
   n/=nn
   if n@view<=0:continue
   color=(col*(.55+.45*max(0,float(n@np.array([.3,-.4,.866]))))).astype(int)
   q=v-origin;xy=np.column_stack((q@right*scale+cx,cy-q@up*scale));dep=q@view
   lo=np.maximum(np.floor(xy.min(axis=0)).astype(int),clip[:2]);hi=np.minimum(np.ceil(xy.max(axis=0)).astype(int),clip[2:])
   if (hi<lo).any():continue
   xx,yy=np.meshgrid(np.arange(lo[0],hi[0]+1)+.5,np.arange(lo[1],hi[1]+1)+.5)
   a,b,c=xy;den=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
   if abs(den)<1e-12:continue
   u=((b[1]-c[1])*(xx-c[0])+(c[0]-b[0])*(yy-c[1]))/den
   v=((c[1]-a[1])*(xx-c[0])+(a[0]-c[0])*(yy-c[1]))/den
   w=1-u-v;zz=u*dep[0]+v*dep[1]+w*dep[2];zb=zbuf[lo[1]:hi[1]+1,lo[0]:hi[0]+1]
   mask=(u>=-1e-8)&(v>=-1e-8)&(w>=-1e-8)&(zz>zb)
   zb[mask]=zz[mask];pixels[lo[1]:hi[1]+1,lo[0]:hi[0]+1][mask]=color
brass=np.array([207,166,72]);bodies=[(mesh(base),np.array([130,151,172]))]
for x,y in mega_holes:
 ins=cyl(4.6,3,x,y,8)-cyl(2.5,5,x,y,7)
 bodies.append((mesh(ins),brass))
for x,y in axes:
 ins=cyl(4.6,5.7,x,y,5.3)-cyl(2.5,8,x,y,4.5)
 bodies.append((mesh(ins),brass))
render(bodies,[1,-1.2,2],np.array([71.5,90,13]),4.15,610,600,[10,190,1205,1000])
im=Image.fromarray(pixels);d=ImageDraw.Draw(im)
f=lambda n:ImageFont.truetype('C:/Windows/Fonts/arial.ttf',n)
b=lambda n:ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf',n)
d.text((40,28),'AJUSTES | Insertos M3 largos y cortos segun cada poste',font=b(39),fill='#19344b')
d.text((40,88),'Alojamientos de 4 mm. Arduino y columna estrecha reforzados; plataforma sin insertos.',font=f(26),fill='#43576b')
d.text((55,155),'Base abierta: 6 insertos cortos del Arduino y 4 largos de suspension',font=b(24),fill='#19344b')
d.text((1260,168),'Dimensiones de alojamiento',font=b(26),fill='#19344b')
d.text((1260,205),'Medidas para insertos de diametro exterior 4,6',font=f(21),fill='#43576b')
d.line([(1220,170),(1220,1010)],fill='#d4dde5',width=2)
d.text((40,1035),'Largos: 4 frontal + 4 tapa + 4 apoyos de plataforma = 12 | Cortos Arduino: 6',font=f(25),fill='#43576b')
d.text((40,1080),'Tornillos previstos: frontal M3x8 | Cierres M3x25 | Plataforma M3x20 | Arduino M3x5',font=f(23),fill='#43576b')
d.text((40,1125),'Imagen previa. Probeta y ajuste fisico pendientes; STL anteriores conservados.',font=f(23),fill='#8b4d31')
# Section diagrams show an insert sunk flush into a blind pocket.
def section(cx,top,post_width,insert_length,title,depth_label):
    scale=19;left=cx-post_width*scale/2;right=cx+post_width*scale/2
    d.text((1260,top-55),title,font=b(25),fill='#19344b')
    y0=top;bottom=top+180
    d.rectangle((left,y0,right,bottom),fill='#8297ab')
    hole_half=4*scale/2;depth=(insert_length+1)*scale
    d.rectangle((cx-hole_half,y0,cx+hole_half,y0+depth),fill='#f5f6f8')
    ins_half=4.6*scale/2;ih=insert_length*scale
    d.rectangle((cx-ins_half,y0,cx+ins_half,y0+ih),fill='#cfa648')
    d.rectangle((cx-1.4*scale,y0,cx+1.4*scale,y0+ih),fill='#f5f6f8')
    d.text((cx+110,y0+12),'M3',font=b(22),fill='#85631d')
    d.text((1260,bottom+16),depth_label,font=f(22),fill='#43576b')
section(1400,320,10,5.7,'Largo: M3 x 5,7 mm','Agujero: 4 mm | Profundidad: 6,7 mm')
section(1400,685,8,3,'Corto Arduino: M3 x 3 mm','Agujero: 4 mm | Profundidad: 4 mm')
im.save(OUT/'Propuesta_insertos_M3.png')
print(json.dumps(insert_details,indent=2))
