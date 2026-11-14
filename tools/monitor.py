import colorsys
import queue
import threading
import time
import os
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports

BAUD = 115200


def hsv_para_hex(h_deg, s, v):
    """Converte H (0-360), S (0-1), V (0-1) para cor hexadecimal (#RRGGBB)."""
    h = max(0.0, min(1.0, (float(h_deg) % 360.0) / 360.0))
    s = max(0.0, min(1.0, float(s)))
    v = max(0.0, min(1.0, float(v)))
    r, g, b = colorsys.hsv_to_rgb(h, s, v)
    return f"#{int(r*255):02x}{int(g*255):02x}{int(b*255):02x}"


class SupervisorTorrador(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Supervisório — Torrador Multissensorial (30 g)")
        self.geometry("920x620")
        self.configure(bg="#181a1f")

        self.ser = None
        self.rodando = False
        self.fila_rx = queue.Queue()
        self.arquivo_csv = None

        self._configurar_estilos()
        self._construir_interface()
        self._atualizar_portas()
        self.after(100, self._processar_fila)

    def _configurar_estilos(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("Card.TFrame", background="#22262e", relief="flat")
        style.configure("Titulo.TLabel", background="#22262e", foreground="#8b949e", font=("Segoe UI", 9, "bold"))
        style.configure("Valor.TLabel", background="#22262e", foreground="#f0f6fc", font=("Consolas", 18, "bold"))
        style.configure("Sub.TLabel", background="#22262e", foreground="#c9d1d9", font=("Consolas", 10))

    def _construir_interface(self):
        # Barra superior de conexão
        top = tk.Frame(self, bg="#121417", pady=8, padx=12)
        top.pack(fill="x")

        tk.Label(top, text="Porta Serial:", bg="#121417", fg="#c9d1d9", font=("Segoe UI", 10)).pack(side="left")
        self.combo_porta = ttk.Combobox(top, width=14, state="readonly")
        self.combo_porta.pack(side="left", padx=6)

        tk.Button(top, text="↻", command=self._atualizar_portas, bg="#2d333b", fg="white", relief="flat", padx=6).pack(side="left")

        self.btn_conectar = tk.Button(
            top, text="Conectar & Gravar Log", command=self._alternar_conexao,
            bg="#238636", fg="white", font=("Segoe UI", 9, "bold"), relief="flat", padx=12, pady=3
        )
        self.btn_conectar.pack(side="left", padx=10)

        self.lbl_arquivo = tk.Label(top, text="Desconectado", bg="#121417", fg="#8b949e", font=("Consolas", 9))
        self.lbl_arquivo.pack(side="right")

        # Faixa de Estado Principal
        banner = tk.Frame(self, bg="#22262e", pady=10, padx=14)
        banner.pack(fill="x", padx=12, pady=(10, 6))

        self.lbl_estado = tk.Label(banner, text="ESTADO: IDLE", bg="#22262e", fg="#58a6ff", font=("Consolas", 16, "bold"))
        self.lbl_estado.pack(side="left")

        self.lbl_tempo = tk.Label(banner, text="Torra: 0.0 s  |  Falha: NONE", bg="#22262e", fg="#c9d1d9", font=("Consolas", 12))
        self.lbl_tempo.pack(side="right")

        # Grid principal (2x2 cartões)
        grid = tk.Frame(self, bg="#181a1f")
        grid.pack(fill="both", expand=True, padx=12, pady=4)
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)
        grid.rowconfigure(0, weight=1)
        grid.rowconfigure(1, weight=1)

        # --- CARTÃO 1: TÉRMICA & CONTROLE ---
        c_term = ttk.Frame(grid, style="Card.TFrame", padding=12)
        c_term.grid(row=0, column=0, sticky="nsew", padx=(0, 6), pady=(0, 6))
        ttk.Label(c_term, text="MALHA TÉRMICA (SIMC PI + FF)", style="Titulo.TLabel").pack(anchor="w")

        self.lbl_bt = ttk.Label(c_term, text="BT: --.-- °C", style="Valor.TLabel")
        self.lbl_bt.pack(anchor="w", pady=(6, 0))

        self.lbl_sp_err = ttk.Label(c_term, text="SP: --.-- °C   |   Erro: --.-- °C", style="Sub.TLabel")
        self.lbl_sp_err.pack(anchor="w", pady=2)

        self.lbl_ror = ttk.Label(c_term, text="RoR: --.-- °C/min", style="Sub.TLabel")
        self.lbl_ror.pack(anchor="w", pady=2)

        self.lbl_atuadores = ttk.Label(c_term, text="Resistência: --.- %   |   Soprador: --.- %", style="Sub.TLabel")
        self.lbl_atuadores.pack(anchor="w", pady=(6, 0))

        # --- CARTÃO 2: VISÃO COMPUTACIONAL ---
        c_vis = ttk.Frame(grid, style="Card.TFrame", padding=12)
        c_vis.grid(row=0, column=1, sticky="nsew", padx=(6, 0), pady=(0, 6))
        ttk.Label(c_vis, text="VISÃO COMPUTACIONAL (OV3660)", style="Titulo.TLabel").pack(anchor="w")

        vis_body = tk.Frame(c_vis, bg="#22262e")
        vis_body.pack(fill="both", expand=True, pady=(8, 0))

        self.swatch_cor = tk.Canvas(vis_body, width=74, height=74, bg="#30363d", highlightthickness=1, highlightbackground="#484f58")
        self.swatch_cor.pack(side="left", padx=(0, 12))

        vis_txt = tk.Frame(vis_body, bg="#22262e")
        vis_txt.pack(side="left", fill="both", expand=True)

        self.lbl_cam_ok = ttk.Label(vis_txt, text="Link Câmera: OFF", style="Sub.TLabel")
        self.lbl_cam_ok.pack(anchor="w")
        self.lbl_hsv = ttk.Label(vis_txt, text="H: --.-°  S: -.--  V: -.--", style="Sub.TLabel")
        self.lbl_hsv.pack(anchor="w", pady=3)
        self.lbl_lab = ttk.Label(vis_txt, text="L*: --.-  a*: --.-  b*: --.-", style="Sub.TLabel")
        self.lbl_lab.pack(anchor="w")

        # --- CARTÃO 3: DETECÇÃO ACÚSTICA (FIRST CRACK) ---
        c_aud = ttk.Frame(grid, style="Card.TFrame", padding=12)
        c_aud.grid(row=1, column=0, sticky="nsew", padx=(0, 6), pady=(6, 0))
        ttk.Label(c_aud, text="DETECTOR ACÚSTICO (FIRST CRACK)", style="Titulo.TLabel").pack(anchor="w")

        self.lbl_armed = ttk.Label(c_aud, text="Status: DESARMADO (armed=0)", style="Sub.TLabel")
        self.lbl_armed.pack(anchor="w", pady=(8, 4))

        self.lbl_snr = ttk.Label(c_aud, text="SNR: 0.00   |   Pops: 0", style="Valor.TLabel")
        self.lbl_snr.pack(anchor="w")

        self.barra_snr = ttk.Progressbar(c_aud, orient="horizontal", length=320, mode="determinate", maximum=10.0)
        self.barra_snr.pack(anchor="w", pady=(8, 4), fill="x")

        self.lbl_fc = ttk.Label(c_aud, text="First Crack registrado em: -- s", style="Sub.TLabel")
        self.lbl_fc.pack(anchor="w")

        # --- CARTÃO 4: DESENVOLVIMENTO & EVENTOS ---
        c_dev = ttk.Frame(grid, style="Card.TFrame", padding=12)
        c_dev.grid(row=1, column=1, sticky="nsew", padx=(6, 0), pady=(6, 0))
        ttk.Label(c_dev, text="DESENVOLVIMENTO & EVENTOS", style="Titulo.TLabel").pack(anchor="w")

        self.lbl_dtr = ttk.Label(c_dev, text="DTR: 0.0 %", style="Valor.TLabel")
        self.lbl_dtr.pack(anchor="w", pady=(6, 0))

        self.lbl_dev_s = ttk.Label(c_dev, text="Tempo de Desenvolvimento: 0.0 s", style="Sub.TLabel")
        self.lbl_dev_s.pack(anchor="w", pady=3)

        self.lbl_evento = ttk.Label(c_dev, text="Último Evento: -", style="Sub.TLabel")
        self.lbl_evento.pack(anchor="w", pady=3)

        # Barra inferior de comandos rápidos e log de mensagens
        bot = tk.Frame(self, bg="#121417", padx=12, pady=8)
        bot.pack(fill="x", pady=(6, 0))

        botoes_rapidos = [
            ("STATUS", "STATUS", "#2d333b"),
            ("START", "START", "#1f6feb"),
            ("CHARGE", "CHARGE", "#238636"),
            ("DROP", "DROP", "#d29922"),
            ("ABORT", "ABORT", "#da3633"),
        ]
        for rotulo, cmd, cor in botoes_rapidos:
            tk.Button(
                bot, text=rotulo, command=lambda c=cmd: self._enviar_cmd(c),
                bg=cor, fg="white", font=("Segoe UI", 9, "bold"), relief="flat", padx=10, pady=3
            ).pack(side="left", padx=(0, 6))

        self.entry_cmd = tk.Entry(bot, bg="#22262e", fg="white", insertbackground="white", font=("Consolas", 10), relief="flat")
        self.entry_cmd.pack(side="left", fill="x", expand=True, padx=(8, 6), ipady=4)
        self.entry_cmd.bind("<Return>", lambda _: self._enviar_entry())

        tk.Button(bot, text="Enviar", command=self._enviar_entry, bg="#2d333b", fg="white", relief="flat", padx=10, pady=3).pack(side="left")

        # Mini caixa só para respostas de texto (STATUS, OK, etc.)
        self.txt_msg = tk.Text(self, height=4, bg="#0d1117", fg="#7ee787", font=("Consolas", 9), relief="flat", padx=10, pady=6)
        self.txt_msg.pack(fill="x", padx=12, pady=(0, 10))

    def _atualizar_portas(self):
        portas = [p.device for p in serial.tools.list_ports.comports()]
        self.combo_porta["values"] = portas
        if portas and not self.combo_porta.get():
            self.combo_porta.current(0)

    def _alternar_conexao(self):
        if self.rodando:
            self.rodando = False
            if self.ser:
                self.ser.close()
            if self.arquivo_csv:
                self.arquivo_csv.close()
            self.btn_conectar.config(text="Conectar & Gravar Log", bg="#238636")
            self.lbl_arquivo.config(text="Desconectado", fg="#8b949e")
            return

        porta = self.combo_porta.get()
        if not porta:
            return

        try:
            self.ser = serial.Serial(porta, BAUD, timeout=0.5)
            time.sleep(1.5)
            self.ser.write(b"MODE;LOG\n")

            pasta_logs = os.path.join("data", "py_monitor_log")
            os.makedirs(pasta_logs, exist_ok=True)

            nome_arquivo = f"torra_{time.strftime('%Y%m%d_%H%M%S')}.csv"
            caminho_csv = os.path.join(pasta_logs, nome_arquivo)

            self.arquivo_csv = open(caminho_csv, "w", encoding="utf-8")
            self.rodando = True
            self.btn_conectar.config(text="Desconectar", bg="#da3633")
            self.lbl_arquivo.config(text=f"Gravando: {caminho_csv}", fg="#3fb950")

            threading.Thread(target=self._thread_serial, daemon=True).start()
        except Exception as e:
            self._log_msg(f"Erro ao abrir {porta}: {e}")

    def _thread_serial(self):
        while self.rodando and self.ser and self.ser.is_open:
            try:
                linha = self.ser.readline().decode("utf-8", errors="replace").strip()
                if linha:
                    if self.arquivo_csv:
                        self.arquivo_csv.write(linha + "\n")
                        self.arquivo_csv.flush()
                    self.fila_rx.put(linha)
            except Exception:
                break

    def _enviar_cmd(self, cmd):
        if self.ser and self.ser.is_open:
            self.ser.write((cmd.strip() + "\n").encode("utf-8"))
            self._log_msg(f"> {cmd.strip()}")

    def _enviar_entry(self):
        cmd = self.entry_cmd.get()
        if cmd.strip():
            self._enviar_cmd(cmd)
            self.entry_cmd.delete(0, "end")

    def _log_msg(self, texto):
        self.txt_msg.insert("end", texto + "\n")
        self.txt_msg.see("end")

    def _processar_fila(self):
        while not self.fila_rx.empty():
            raw = self.fila_rx.get_nowait()
            if not raw.startswith("D,"):
                self._log_msg(raw)
                continue

            p = raw.split(",")
            if len(p) < 25:
                continue

            _, t_ms, state, bt, sp, ror, heater, fan, \
            hue, sat, val, L, a, b, cam_ok, \
            pops, armed, snr, event, drop, \
            roast_s, dev_s, dtr, fc_s, fault = p[:25]

            bt_f, sp_f = float(bt), float(sp)
            erro = sp_f - bt_f if sp_f > 0 else 0.0

            self.lbl_estado.config(text=f"ESTADO: {state}")
            self.lbl_tempo.config(text=f"Torra: {float(roast_s):.1f} s  |  Falha: {fault}")

            self.lbl_bt.config(text=f"BT: {bt_f:.2f} °C")
            self.lbl_sp_err.config(text=f"SP: {sp_f:.2f} °C   |   Erro: {erro:+.2f} °C")
            self.lbl_ror.config(text=f"RoR: {float(ror):+.2f} °C/min")
            self.lbl_atuadores.config(text=f"Resistência: {float(heater):.1f} %   |   Soprador: {float(fan):.1f} %")

            cam_ativa = (cam_ok == "1")
            self.lbl_cam_ok.config(
                text="Link Câmera: OK (1)" if cam_ativa else "Link Câmera: SEM SINAL (0)",
                foreground="#3fb950" if cam_ativa else "#f85149"
            )
            self.lbl_hsv.config(text=f"H: {float(hue):.1f}°  S: {float(sat):.2f}  V: {float(val):.2f}")
            self.lbl_lab.config(text=f"L*: {float(L):.1f}  a*: {float(a):+.1f}  b*: {float(b):+.1f}")
            if cam_ativa:
                self.swatch_cor.config(bg=hsv_para_hex(hue, sat, val))

            armado = (armed == "1")
            snr_f = float(snr)
            self.lbl_armed.config(
                text="Status: ARMADO (monitorando estalos)" if armado else "Status: DESARMADO (armed=0)",
                foreground="#3fb950" if armado else "#8b949e"
            )
            self.lbl_snr.config(text=f"SNR: {snr_f:.2f}   |   Pops: {pops}")
            self.barra_snr["value"] = min(10.0, snr_f)
            self.lbl_fc.config(text=f"First Crack registrado em: {fc_s} s" if float(fc_s) > 0 else "First Crack registrado em: -- s")

            self.lbl_dtr.config(text=f"DTR: {float(dtr)*100.0:.1f} %")
            self.lbl_dev_s.config(text=f"Tempo de Desenvolvimento: {float(dev_s):.1f} s")
            if event:
                self.lbl_evento.config(text=f"Último Evento: {event}")

        self.after(100, self._processar_fila)


if __name__ == "__main__":
    app = SupervisorTorrador()
    app.mainloop()