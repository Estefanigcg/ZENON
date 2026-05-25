import tkinter as tk
from tkinter import ttk, messagebox
import serial, threading, time, os
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

# --- Variables Globales---
bt = None
ejecutando_hilo = False
x_hist, y_hist, xd_hist, yd_hist, t_hist = [], [], [], [], []
ultimo_refresco = 0
MAX_PUNTOS = 1000


# --- Funciones de Lógica de Comunicación ---
def conectar():
    global bt, ejecutando_hilo
    try:
        bt = serial.Serial(ent_port.get(), 115200, timeout=0.01)
        bt.reset_input_buffer()
        btn_conectar.config(text="SISTEMA CONECTADO", bg="#4CAF50", fg="white", state="disabled")
        ejecutando_hilo = True
        threading.Thread(target=escuchar_bt, daemon=True).start()
    except Exception as e:
        messagebox.showerror("Error de Conexión", f"No se pudo abrir el puerto: {e}")


def enviar():
    if bt and bt.is_open:
        bt.reset_input_buffer()
        bt.reset_output_buffer()
        x_hist.clear()
        y_hist.clear()
        xd_hist.clear()
        yd_hist.clear()
        t_hist.clear()

        opc_map = {"Punto a Punto": 1, "Círculo": 2, "Infinito": 3, "Cuatrifolia": 4, "Corazon": 5, "Splines": 6}
        opc = opc_map[combo.get()]

        msg = f"{opc},{e1.get()},{e2.get()},{et.get()}\n"
        bt.write(msg.encode())
        lbl_s.config(text="ESTADO: EJECUTANDO TRAYECTORIA", fg="#2196F3")
    else:
        messagebox.showwarning("Aviso", "Conecta el dispositivo vía Bluetooth primero")


def escuchar_bt():
    global ultimo_refresco
    while ejecutando_hilo:
        if bt and bt.in_waiting > 0:
            try:
                if bt.in_waiting > 500:
                    bt.reset_input_buffer()
                    continue
                linea = bt.readline().decode('utf-8').strip()
                if "WAIT" in linea:
                    root.after(0, lambda: lbl_s.config(text="ESTADO: ROBOT EN ESPERA", fg="#4CAF50"))
                elif "FIN" in linea:
                    def mostrar_resumen():
                        lbl_s.config(text="ESTADO: MISIÓN FINALIZADA", fg="#F44336")
                        if x_hist and xd_hist and t_hist:

                            # --- Cálculo de Errores ---
                            errores_cuadrados = [
                                (xd_hist[i] - x_hist[i]) ** 2 + (yd_hist[i] - y_hist[i]) ** 2
                                for i in range(len(x_hist))
                            ]
                            error_rms = (sum(errores_cuadrados) / len(errores_cuadrados)) ** 0.5

                            err_x_promedio = sum(abs(xd_hist[i] - x_hist[i]) for i in range(len(x_hist))) / len(x_hist)
                            err_y_promedio = sum(abs(yd_hist[i] - y_hist[i]) for i in range(len(y_hist))) / len(y_hist)

                            win_res = tk.Toplevel(root)
                            win_res.title("Análisis de Misión (Deseado vs Real)")
                            win_res.geometry("1200x950")
                            win_res.configure(bg="#F0F2F5")

                            msg_rms = f"Error RMS (trayectoria completa): {error_rms:.4f} m"
                            tk.Label(win_res, text=msg_rms, font=("Segoe UI", 18, "bold"), bg="#F0F2F5",
                                     fg="#2D3748").pack(pady=(15, 5))

                            msg_final = (
                                f"Error Promedio Trayectoria | X: {err_x_promedio:.4f} m | Y: {err_y_promedio:.4f} m")
                            tk.Label(win_res, text=msg_final, font=("Segoe UI", 16), bg="#F0F2F5", fg="#718096").pack(
                                pady=(0, 15))

                            fig2, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 10), dpi=100)
                            fig2.patch.set_facecolor('#F0F2F5')
                            fig2.subplots_adjust(hspace=0.5)

                            # Eje X - Formato Reporte
                            ax1.set_title("Posición en X vs Tiempo", fontsize=24, fontweight='bold')
                            ax1.plot(t_hist, x_hist, 'b-', label='X Real', linewidth=4.0)
                            ax1.plot(t_hist, xd_hist, 'r--', label='X Deseado', linewidth=4.0)
                            ax1.set_ylabel("Eje X (m)", fontsize=20)
                            ax1.tick_params(axis='both', labelsize=18)
                            ax1.grid(True, linestyle='--', alpha=0.7, linewidth=1.5)
                            ax1.legend(loc="upper right", fontsize=16)

                            # Eje Y - Formato Reporte
                            ax2.set_title("Posición en Y vs Tiempo", fontsize=24, fontweight='bold')
                            ax2.plot(t_hist, y_hist, 'b-', label='Y Real', linewidth=4.0)
                            ax2.plot(t_hist, yd_hist, 'r--', label='Y Deseado', linewidth=4.0)
                            ax2.set_xlabel("Tiempo (s)", fontsize=20)
                            ax2.set_ylabel("Eje Y (m)", fontsize=20)
                            ax2.tick_params(axis='both', labelsize=18)
                            ax2.grid(True, linestyle='--', alpha=0.7, linewidth=1.5)
                            ax2.legend(loc="upper right", fontsize=16)

                            canvas2 = FigureCanvasTkAgg(fig2, master=win_res)
                            canvas2.get_tk_widget().pack(fill=tk.BOTH, expand=True, padx=30, pady=(0, 20))
                            canvas2.draw()

                            # Guardado en Descargas
                            try:
                                ruta_descargas = os.path.join(os.path.expanduser('~'), 'Downloads')
                                timestamp = int(time.time())
                                nombre_archivo = os.path.join(ruta_descargas, f"reporte_error_{timestamp}.png")

                                # Exportación en alta resolución (200 dpi)
                                fig2.savefig(nombre_archivo, dpi=200, bbox_inches='tight')
                                tk.Label(win_res, text=f"Guardado en: {nombre_archivo}", font=("Segoe UI", 12, "bold"),
                                         bg="#F0F2F5", fg="#38A169").pack(pady=(0, 15))
                            except Exception as e:
                                tk.Label(win_res, text=f"Error al guardar: {e}", font=("Segoe UI", 12), bg="#F0F2F5",
                                         fg="#E53E3E").pack(pady=(0, 15))

                    root.after(0, mostrar_resumen)
                else:
                    v = [float(p) for p in linea.split(',')]
                    if len(v) == 5:
                        t_hist.append(v[0])
                        x_hist.append(v[1])
                        y_hist.append(v[2])
                        xd_hist.append(v[3])
                        yd_hist.append(v[4])
                        if len(x_hist) > MAX_PUNTOS:
                            t_hist.pop(0)
                            x_hist.pop(0)
                            y_hist.pop(0)
                            xd_hist.pop(0)
                            yd_hist.pop(0)

                        root.after(0, lambda val=v[0]: lbl_cronometro.config(text=f"{val:.2f} s"))
                        ahora = time.time()
                        if ahora - ultimo_refresco > 0.1:
                            root.after(0, actualizar_grafica)
                            ultimo_refresco = ahora
            except:
                pass
        time.sleep(0.001)


def actualizar_grafica():
    if x_hist:
        l_r.set_data(x_hist, y_hist)
        l_d.set_data(xd_hist, yd_hist)
        ax.relim()
        ax.autoscale_view()
        canvas.draw_idle()


def actualizar_labels(event):
    seleccion = combo.get()
    if seleccion == "Punto a Punto":
        lbl_d1.config(text="Coordenada X Final (m):")
        lbl_d2.config(text="Coordenada Y Final (m):")
        e1.delete(0, tk.END);
        e1.insert(0, "0.8")
        e2.delete(0, tk.END);
        e2.insert(0, "0.8")
    elif seleccion == "Círculo":
        lbl_d1.config(text="Radio del Círculo (m):")
        lbl_d2.config(text="Velocidad Angular (w):")
        e1.delete(0, tk.END);
        e1.insert(0, "0.5")
        e2.delete(0, tk.END);
        e2.insert(0, "0.4")
    elif seleccion == "Cuatrifolia" or seleccion == "Infinito":
        lbl_d1.config(text="Amplitud / Radio (m):")
        lbl_d2.config(text="Frecuencia (w):")
        e1.delete(0, tk.END);
        e1.insert(0, "0.65")
        e2.delete(0, tk.END);
        e2.insert(0, "0.3")
    elif seleccion == "Corazon":
        lbl_d1.config(text="Tamaño (m):")
        lbl_d2.config(text="Frecuencia (w):")
        e1.delete(0, tk.END);
        e1.insert(0, "1")
        e2.delete(0, tk.END);
        e2.insert(0, "0.2")
    elif seleccion == "Splines":
        lbl_d1.config(text="Diseño (1: Cuadrado, 2: Onda):")
        lbl_d2.config(text="No necesario:")
        e1.delete(0, tk.END);
        e1.insert(0, "1.0")
        e2.delete(0, tk.END);
        e2.insert(0, "0.0")


root = tk.Tk()
root.title("ZENON")
root.geometry("1200x700")
root.configure(bg="#F0F2F5")

style = ttk.Style()
style.configure("TCombobox", padding=5)

f = tk.Frame(root, padx=25, pady=25, bg="white", relief="flat")
f.pack(side=tk.LEFT, fill=tk.Y)

tk.Label(f, text="CONTROL DE MISIÓN", font=("Segoe UI", 14, "bold"), bg="white", fg="#1A202C").pack(pady=(0, 20))

tk.Label(f, text="PUERTO COM:", font=("Segoe UI", 9, "bold"), bg="white", fg="#718096").pack(anchor="w")
ent_port = tk.Entry(f, font=("Consolas", 11), bg="#EDF2F7", relief="flat", justify="center")
ent_port.insert(0, "COM5")
ent_port.pack(fill=tk.X, pady=(5, 10))

btn_conectar = tk.Button(f, text="CONECTAR DISPOSITIVO", font=("Segoe UI", 10, "bold"),
                         bg="#E2E8F0", fg="#2D3748", relief="flat", command=conectar, cursor="hand2")
btn_conectar.pack(fill=tk.X, pady=(0, 20))

tk.Frame(f, height=1, bg="#E2E8F0").pack(fill=tk.X, pady=10)

tk.Label(f, text="TRAYECTORIA:", font=("Segoe UI", 9, "bold"), bg="white", fg="#718096").pack(anchor="w")
combo = ttk.Combobox(f, values=["Punto a Punto", "Círculo", "Infinito", "Cuatrifolia", "Corazon", "Splines"],
                     state="readonly", font=("Segoe UI", 10))
combo.current(1)
combo.pack(fill=tk.X, pady=(5, 20))
combo.bind("<<ComboboxSelected>>", actualizar_labels)

lbl_d1 = tk.Label(f, text="Radio del Círculo (m):", font=("Segoe UI", 9, "bold"), bg="white", fg="#4A5568")
lbl_d1.pack(anchor="w")
e1 = tk.Entry(f, font=("Consolas", 11), bg="#EDF2F7", relief="flat");
e1.insert(0, "0.5");
e1.pack(fill=tk.X, pady=(5, 15))

lbl_d2 = tk.Label(f, text="Frecuencia (w):", font=("Segoe UI", 9, "bold"), bg="white", fg="#4A5568")
lbl_d2.pack(anchor="w")
e2 = tk.Entry(f, font=("Consolas", 11), bg="#EDF2F7", relief="flat");
e2.insert(0, "0.4");
e2.pack(fill=tk.X, pady=(5, 15))

tk.Label(f, text="Tiempo Final (tf):", font=("Segoe UI", 9, "bold"), bg="white", fg="#4A5568").pack(anchor="w")
et = tk.Entry(f, font=("Consolas", 11), bg="#EDF2F7", relief="flat");
et.insert(0, "30");
et.pack(fill=tk.X, pady=(5, 25))

tk.Label(f, text="TIEMPO TRANSCURRIDO", font=("Segoe UI", 8, "bold"), bg="white", fg="#A0AEC0").pack()
lbl_cronometro = tk.Label(f, text="0.00 s", font=("Consolas", 28, "bold"), bg="white", fg="#2D3748")
lbl_cronometro.pack(pady=(0, 25))

btn_run = tk.Button(f, text="EJECUTAR", font=("Segoe UI", 12, "bold"),
                    bg="#ED8936", fg="white", relief="flat", command=enviar, cursor="hand2")
btn_run.pack(fill=tk.X, pady=10)

lbl_s = tk.Label(f, text="ESTADO: OFFLINE", font=("Segoe UI", 9, "bold"), bg="white", fg="#A0AEC0")
lbl_s.pack(pady=10)

# Gráfica en vivo
fig, ax = plt.subplots(figsize=(7, 7), dpi=100)
fig.patch.set_facecolor('#F0F2F5')
ax.set_facecolor('white')
ax.set_aspect('equal')
ax.grid(True, linestyle='--', alpha=0.5, color="#CBD5E0")
ax.set_title("ZENON monitoreo", fontdict={'fontsize': 14, 'fontweight': 'bold', 'color': '#2D3748'}, pad=20)
ax.set_xlabel("Eje X (metros)", fontsize=10, color="#4A5568")
ax.set_ylabel("Eje Y (metros)", fontsize=10, color="#4A5568")

l_r, = ax.plot([], [], 'b-', label='Trayectoria Real (xh, yh)', linewidth=1.8, antialiased=True)
l_d, = ax.plot([], [], 'r--', label='Referencia (xd, yd)', linewidth=1.2, alpha=0.8)
ax.legend(loc="upper right", frameon=True, facecolor="white", edgecolor="#E2E8F0")

canvas = FigureCanvasTkAgg(fig, master=root)
canvas.get_tk_widget().pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=30, pady=30)


def on_closing():
    global ejecutando_hilo
    ejecutando_hilo = False
    if bt and bt.is_open: bt.close()
    root.destroy()


root.protocol("WM_DELETE_WINDOW", on_closing)
root.mainloop()