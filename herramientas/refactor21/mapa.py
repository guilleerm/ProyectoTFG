import json,re
F=json.load(open('funcs.json'))
M={}
def put(mod,names):
    for n in names.split(): M[n]=mod
put('hw','lut_error nombre_reset crc_prod prod_valido nvs_arranque nvs_marcha grabar_nvs_valores grabar_nvs_produccion borrar_nvs_produccion grabar_tablas fijar_uq_max sh2_event_cb imu_hora_muestra on_sensor imu_robot drain_pending_reports eq_foto_publicar imu_aplicar_tasa tarea_imu eq_foto eq_edad_us vigilante_tanda tarea_vigilante preparar_vigilante us_a_duty duty_a_us servo_us_limitado servo_theta_de_us servo_ledc_init servo_aplicar servo_control_tick adc_init bat_volts')
put('ctl','avisar pos_kxd_critico pos_kxd_actual pos_kxd_como_kv seg_empezar seg_cerrar seg_pasada envolver180 gir_empezar gir_publicar gir_cerrar gir_pasada alt_theta_L alt_destino alt_base_actual alt_fijar_base alt_rampa_empezar alt_rampa_pasada alt_rampa_parar alt_seg_publicar alt_seg_cerrar alt_seg_empezar alt_aplicar_tabla alt_seg_pasada eq_cerrar eqv_sumar arr_usa arr_angulo arr_vel arr_mandar arr_acabar arr_cerrar_rampa arr_pasada parar_todo cortar eq_ley eq_entrar eq_r_revisar eq_e_muestrear arrancar_produccion calibrar linealidad medir_tabla aplicar_orden tarea_lazo tarea_perro enviar')
put('ui','nombre_sentido texto_corte nombre_corte texto_eq_motivo texto_eq_rechazo texto_rechazo recoger_ventana recoger_imu resumen imprimir_bloqueo imprimir_pulso texto_pos imprimir_seg imprimir_avisos en_mandada marca tecla_captura tecla_pendulo pend_analizar imu_tick eq_linea informar ayuda __attribute__ tecla_panico tecla leer_teclado tarea_informe teclado_init')
put('md','md_t_s md_cambiar md_motores_sin_par md_abortar md_erguido md_zona_muerta md_mac_txt md_nvs_leer_mac md_nvs_tick mando_matar md_tramo_cerrar md_tramo_tick md_volcar mando_filtrar_tecla mando_tick md_linea_c')
put('main','app_main')
miss=[f['name'] for f in F if f['name'] not in M]; print('sin modulo',miss)
G={}
for f in F:
    for g in f['globs']: G.setdefault(g,set()).add(M[f['name']])
gl=json.load(open('globales.json'))
cross={g:m for g,m in G.items() if len(m)>1}
print('globales',len(gl),'usadas',len(G),'en >1 modulo',len(cross))
from collections import Counter
print(Counter(tuple(sorted(m)) for m in cross.values()).most_common())
# cross calls
cc=Counter()
for f in F:
    for c in f['calls']:
        if M[c]!=M[f['name']]: cc[(M[f['name']],M[c],c)]+=1
iface={}
for (a,b,c),k in cc.items(): iface.setdefault(b,set()).add(c)
for b,s in iface.items(): print(b,len(s),sorted(s))
json.dump({k:sorted(v) for k,v in G.items()},open('glob_mod.json','w'))
json.dump(M,open('func_mod.json','w'))
