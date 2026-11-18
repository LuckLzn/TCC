import colorsys
import os
import queue
import re
import threading
import time
import tkinter as tk
from tkinter import ttk
import serial
import serial.tools.list_ports

from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

BAUD = 115200

# Um botão de início por perfil; a cor do botão lembra a cor alvo do perfil.
PERFIS = [
    ("HTST", "clara", "#c69c6d", "#181a1f"),
    ("MTMT", "média", "#8b5a2b", "white"),
    ("LTLT", "escura", "#4a2c17", "white"),
]
ESTADOS_LIVRES = ("IDLE", "DONE")  # o firmware só aceita START nesses estados
# Pronto para carga: mesmo critério do firmware (FsmConfig::preheat_band_c / preheat_settle_s).
PREAQ_BANDA_C = 1.5
PREAQ_ESTAVEL_S = 60

_RE_STATUS = re.compile(r"estado=(\w+)\s+perfil=(\w+)")


def parse_status(linha: str):
    """Extrai (estado, perfil) da resposta do STATUS ("# estado=IDLE perfil=MTMT ...")."""
    m = _RE_STATUS.search(linha)
    return (m.group(1), m.group(2)) if m else None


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
        self.geometry("1280x740")
        self.configure(bg="#181a1f")

        self.ser = None
        self.rodando = False
        self.fila_rx = queue.Queue()
        self.arquivo_csv = None
        self.cabecalho_salvo = False
        self.perfil_esp = None    # perfil selecionado no ESP (lido do STATUS)
        self.estado_esp = None    # estado da FSM (linhas D ou STATUS)
        self.btns_perfil = {}
        self.preaq_estavel_s = 0  # segundos seguidos com a BT na banda da carga

        # Buffers do gráfico em tempo real
        self.t0_ms = None
        self.hist_t = []
        self.hist_bt = []
        self.hist_sp = []
        self.hist_heater = []
        self.hist_fan = []

        self._configurar_estilos()
        self._construir_interface()
        self._atualizar_portas()
        self.after(100, self._processar_fila)

    def _configurar_estilos(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure("Card.TFrame", background="#22262e", relief="flat")
        style.configure("Titulo.TLabel", background="#22262e", foreground="#8b949e", font=("Segoe UI", 9, "bold"))
        style.configure("Valor.TLabel", background="#22262e", foreground="#f0f6fc", font=("Consolas", 16, "bold"))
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

        tk.Button(
            top, text="Limpar Gráfico", command=self._limpar_grafico,
            bg="#2d333b", fg="#c9d1d9", font=("Segoe UI", 9), relief="flat", padx=10, pady=3
        ).pack(side="left", padx=4)

        self.lbl_arquivo = tk.Label(top, text="Desconectado", bg="#121417", fg="#8b949e", font=("Consolas", 9))
        self.lbl_arquivo.pack(side="right")

        # Faixa de Estado Principal
        banner = tk.Frame(self, bg="#22262e", pady=8, padx=14)
        banner.pack(fill="x", padx=12, pady=(8, 6))

        self.lbl_estado = tk.Label(banner, text="ESTADO: IDLE", bg="#22262e", fg="#58a6ff", font=("Consolas", 15, "bold"))
        self.lbl_estado.pack(side="left")

        self.lbl_perfil = tk.Label(banner, text="PERFIL NO ESP: ?", bg="#22262e", fg="#8b949e",
                                   font=("Consolas", 15, "bold"))
        self.lbl_perfil.pack(side="left", padx=(28, 0))

        self.lbl_tempo = tk.Label(banner, text="Torra: 0.0 s  |  Falha: NONE", bg="#22262e", fg="#c9d1d9", font=("Consolas", 12))
        self.lbl_tempo.pack(side="right")

        # Área central dividida: Esquerda (4 cartões) | Direita (Gráfico em tempo real)
        corpo = tk.Frame(self, bg="#181a1f")
        corpo.pack(fill="both", expand=True, padx=12, pady=4)
        corpo.columnconfigure(0, weight=2)
        corpo.columnconfigure(1, weight=3)
        corpo.rowconfigure(0, weight=1)

        # --- COLUNA ESQUERDA: 4 CARTÕES ---
        col_esq = tk.Frame(corpo, bg="#181a1f")
        col_esq.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        col_esq.columnconfigure(0, weight=1)
        for r in range(4):
            col_esq.rowconfigure(r, weight=1)

        # CARTÃO 1: TÉRMICA & CONTROLE
        c_term = ttk.Frame(col_esq, style="Card.TFrame", padding=10)
        c_term.grid(row=0, column=0, sticky="nsew", pady=(0, 6))
        ttk.Label(c_term, text="MALHA TÉRMICA (SIMC PI + FF)", style="Titulo.TLabel").pack(anchor="w")

        self.lbl_bt = ttk.Label(c_term, text="BT: --.-- °C", style="Valor.TLabel")
        self.lbl_bt.pack(anchor="w", pady=(2, 0))

        self.lbl_sp_err = ttk.Label(c_term, text="SP: --.-- °C   |   Erro: --.-- °C", style="Sub.TLabel")
        self.lbl_sp_err.pack(anchor="w")

        self.lbl_ror = ttk.Label(c_term, text="RoR: --.-- °C/min", style="Sub.TLabel")
        self.lbl_ror.pack(anchor="w")

        self.lbl_atuadores = ttk.Label(c_term, text="Resistência: --.- %   |   Soprador: --.- %", style="Sub.TLabel")
        self.lbl_atuadores.pack(anchor="w")

        # CARTÃO 2: VISÃO COMPUTACIONAL
        c_vis = ttk.Frame(col_esq, style="Card.TFrame", padding=10)
        c_vis.grid(row=1, column=0, sticky="nsew", pady=(0, 6))
        ttk.Label(c_vis, text="VISÃO COMPUTACIONAL (OV3660)", style="Titulo.TLabel").pack(anchor="w")

        vis_body = tk.Frame(c_vis, bg="#22262e")
        vis_body.pack(fill="both", expand=True, pady=(4, 0))

        self.swatch_cor = tk.Canvas(vis_body, width=58, height=58, bg="#30363d", highlightthickness=1, highlightbackground="#484f58")
        self.swatch_cor.pack(side="left", padx=(0, 10))

        vis_txt = tk.Frame(vis_body, bg="#22262e")
        vis_txt.pack(side="left", fill="both", expand=True)

        self.lbl_cam_ok = ttk.Label(vis_txt, text="Link Câmera: OFF", style="Sub.TLabel")
        self.lbl_cam_ok.pack(anchor="w")
        self.lbl_hsv = ttk.Label(vis_txt, text="H: --.-°  S: -.--  V: -.--", style="Sub.TLabel")
        self.lbl_hsv.pack(anchor="w", pady=2)
        self.lbl_lab = ttk.Label(vis_txt, text="L*: --.-  a*: --.-  b*: --.-", style="Sub.TLabel")
        self.lbl_lab.pack(anchor="w")

        # CARTÃO 3: DETECÇÃO ACÚSTICA
        c_aud = ttk.Frame(col_esq, style="Card.TFrame", padding=10)
        c_aud.grid(row=2, column=0, sticky="nsew", pady=(0, 6))
        ttk.Label(c_aud, text="DETECTOR ACÚSTICO (FIRST CRACK)", style="Titulo.TLabel").pack(anchor="w")

        self.lbl_armed = ttk.Label(c_aud, text="Status: DESARMADO (armed=0)", style="Sub.TLabel")
        self.lbl_armed.pack(anchor="w", pady=(2, 2))

        self.lbl_snr = ttk.Label(c_aud, text="SNR: 0.00   |   Pops: 0", style="Valor.TLabel")
        self.lbl_snr.pack(anchor="w")

        self.barra_snr = ttk.Progressbar(c_aud, orient="horizontal", length=280, mode="determinate", maximum=10.0)
        self.barra_snr.pack(anchor="w", pady=4, fill="x")

        self.lbl_fc = ttk.Label(c_aud, text="First Crack registrado em: -- s", style="Sub.TLabel")
        self.lbl_fc.pack(anchor="w")

        # CARTÃO 4: DESENVOLVIMENTO & EVENTOS
        c_dev = ttk.Frame(col_esq, style="Card.TFrame", padding=10)
        c_dev.grid(row=3, column=0, sticky="nsew")
        ttk.Label(c_dev, text="DESENVOLVIMENTO & EVENTOS", style="Titulo.TLabel").pack(anchor="w")

        self.lbl_dtr = ttk.Label(c_dev, text="DTR: 0.0 %", style="Valor.TLabel")
        self.lbl_dtr.pack(anchor="w", pady=(2, 0))

        self.lbl_dev_s = ttk.Label(c_dev, text="Tempo de Desenvolvimento: 0.0 s", style="Sub.TLabel")
        self.lbl_dev_s.pack(anchor="w")

        self.lbl_evento = ttk.Label(c_dev, text="Último Evento: -", style="Sub.TLabel")
        self.lbl_evento.pack(anchor="w")

        # --- COLUNA DIREITA: GRÁFICO EM TEMPO REAL ---
        c_plot = ttk.Frame(corpo, style="Card.TFrame", padding=8)
        c_plot.grid(row=0, column=1, sticky="nsew")

        self.fig = Figure(figsize=(6.8, 4.8), dpi=100, facecolor="#22262e")
        self.ax_temp = self.fig.add_subplot(111)
        self.ax_temp.set_facecolor("#161b22")
        self.ax_pct = self.ax_temp.twinx()

        # Estilização dos eixos (tema escuro)
        self.ax_temp.set_xlabel("Tempo da sessão (s)", color="#c9d1d9", fontsize=9)
        self.ax_temp.set_ylabel("Temperatura (°C)", color="#ff7b72", fontsize=9)
        self.ax_pct.set_ylabel("Atuadores (%)", color="#ffa657", fontsize=9)

        self.ax_temp.tick_params(axis="x", colors="#8b949e", labelsize=8)
        self.ax_temp.tick_params(axis="y", colors="#ff7b72", labelsize=8)
        self.ax_pct.tick_params(axis="y", colors="#ffa657", labelsize=8)

        for spine in self.ax_temp.spines.values():
            spine.set_color("#30363d")
        for spine in self.ax_pct.spines.values():
            spine.set_color("#30363d")

        self.ax_temp.set_ylim(0, 260)
        self.ax_pct.set_ylim(-2, 105)
        self.ax_temp.grid(True, linestyle="--", linewidth=0.5, color="#30363d", alpha=0.8)

        # Linhas iniciais vazias
        (self.ln_bt,) = self.ax_temp.plot([], [], color="#ff7b72", linewidth=2.0, label="BT (°C)")
        (self.ln_sp,) = self.ax_temp.plot([], [], color="#58a6ff", linewidth=1.6, linestyle="--", label="SP (°C)")
        (self.ln_heater,) = self.ax_pct.plot([], [], color="#ffa657", linewidth=1.3, alpha=0.85, label="Resistência (%)")
        (self.ln_fan,) = self.ax_pct.plot([], [], color="#3fb950", linewidth=1.3, linestyle=":", alpha=0.9, label="Soprador (%)")

        # Legenda unificada dos dois eixos
        linhas = [self.ln_bt, self.ln_sp, self.ln_heater, self.ln_fan]
        rotulos = [l.get_label() for l in linhas]
        leg = self.ax_temp.legend(
            linhas, rotulos, loc="upper left", frameon=True,
            facecolor="#22262e", edgecolor="#30363d", fontsize=8
        )
        for txt in leg.get_texts():
            txt.set_color("#c9d1d9")

        self.fig.tight_layout()
        self.canvas_plot = FigureCanvasTkAgg(self.fig, master=c_plot)
        self.canvas_plot.get_tk_widget().pack(fill="both", expand=True)

        # Barra inferior de comandos rápidos e log de mensagens
        bot = tk.Frame(self, bg="#121417", padx=12, pady=8)
        bot.pack(fill="x", pady=(6, 0))

        tk.Button(
            bot, text="STATUS", command=lambda: self._enviar_cmd("STATUS"),
            bg="#2d333b", fg="white", font=("Segoe UI", 9, "bold"), relief="flat", padx=10, pady=3
        ).pack(side="left", padx=(0, 10))

        # START;<perfil>: um botão por perfil (só vale em IDLE/DONE; o firmware ignora no meio da torra)
        for nome, cor_alvo, bg, fg in PERFIS:
            btn = tk.Button(
                bot, text=f"▶ {nome} ({cor_alvo})", command=lambda n=nome: self._iniciar_perfil(n),
                bg=bg, fg=fg, activebackground=bg, disabledforeground="#6e7681",
                font=("Segoe UI", 9, "bold"), relief="flat", bd=0, padx=10, pady=3,
                highlightthickness=0,
            )
            btn.pack(side="left", padx=(0, 6))
            self.btns_perfil[nome] = btn

        for rotulo, cmd, cor in [("CHARGE", "CHARGE", "#238636"), ("DROP", "DROP", "#d29922"),
                                 ("ABORT", "ABORT", "#da3633")]:
            tk.Button(
                bot, text=rotulo, command=lambda c=cmd: self._enviar_cmd(c),
                bg=cor, fg="white", font=("Segoe UI", 9, "bold"), relief="flat", padx=10, pady=3
            ).pack(side="left", padx=(10 if rotulo == "CHARGE" else 0, 6))
        self._atualizar_perfil()

        self.entry_cmd = tk.Entry(bot, bg="#22262e", fg="white", insertbackground="white", font=("Consolas", 10), relief="flat")
        self.entry_cmd.pack(side="left", fill="x", expand=True, padx=(8, 6), ipady=4)
        self.entry_cmd.bind("<Return>", lambda _: self._enviar_entry())

        tk.Button(bot, text="Enviar", command=self._enviar_entry, bg="#2d333b", fg="white", relief="flat", padx=10, pady=3).pack(side="left")

        # Mini caixa só para respostas de texto (STATUS, OK, etc.)
        self.txt_msg = tk.Text(self, height=4, bg="#0d1117", fg="#7ee787", font=("Consolas", 9), relief="flat", padx=10, pady=6)
        self.txt_msg.pack(fill="x", padx=12, pady=(0, 10))

    def _iniciar_perfil(self, nome):
        if self.estado_esp not in (None,) + ESTADOS_LIVRES:
            self._log_msg(f"# torra em andamento ({self.estado_esp}): START;{nome} ignorado")
            return
        self._enviar_cmd(f"START;{nome}")  # a saída de IDLE/DONE dispara o STATUS que confirma o perfil

    def _atualizar_perfil(self):
        """Mostra o perfil do ESP e realça o botão dele; trava os botões durante a torra."""
        conectado = self.ser is not None and self.ser.is_open
        info = {n: (alvo, bg, fg) for n, alvo, bg, fg in PERFIS}
        if self.perfil_esp:
            alvo, bg, fg = info.get(self.perfil_esp, ("", "#22262e", "#c9d1d9"))
            em_torra = self.estado_esp not in (None,) + ESTADOS_LIVRES
            rotulo = "PERFIL EM TORRA" if em_torra else "PERFIL NO ESP"
            self.lbl_perfil.config(text=f" {rotulo}: {self.perfil_esp}" + (f" ({alvo}) " if alvo else " "),
                                   bg=bg, fg=fg)
        else:
            self.lbl_perfil.config(text="PERFIL NO ESP: ?" if conectado else "PERFIL NO ESP: --",
                                   fg="#8b949e", bg="#22262e")
        livre = conectado and self.estado_esp in (None,) + ESTADOS_LIVRES
        for nome, btn in self.btns_perfil.items():
            ativo = nome == self.perfil_esp
            btn.config(state="normal" if livre else "disabled",
                       relief="solid" if ativo else "flat", bd=2 if ativo else 0)

    def _limpar_grafico(self):
        self.t0_ms = None
        self.hist_t.clear()
        self.hist_bt.clear()
        self.hist_sp.clear()
        self.hist_heater.clear()
        self.hist_fan.clear()
        self._atualizar_grafico()

    def _atualizar_grafico(self):
        self.ln_bt.set_data(self.hist_t, self.hist_bt)
        self.ln_sp.set_data(self.hist_t, self.hist_sp)
        self.ln_heater.set_data(self.hist_t, self.hist_heater)
        self.ln_fan.set_data(self.hist_t, self.hist_fan)

        if self.hist_t:
            x_max = max(60.0, self.hist_t[-1] + 5.0)
            self.ax_temp.set_xlim(0.0, x_max)
            y_max = max(240.0, max(max(self.hist_bt), max(self.hist_sp)) + 15.0)
            self.ax_temp.set_ylim(0.0, y_max)
        else:
            self.ax_temp.set_xlim(0.0, 60.0)
            self.ax_temp.set_ylim(0.0, 260.0)

        self.canvas_plot.draw_idle()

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
            self.perfil_esp = self.estado_esp = None
            self._atualizar_perfil()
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
            self.cabecalho_salvo = False
            self._limpar_grafico()
            self.rodando = True
            self.btn_conectar.config(text="Desconectar", bg="#da3633")
            self.lbl_arquivo.config(text=f"Gravando: {caminho_csv}", fg="#3fb950")

            threading.Thread(target=self._thread_serial, daemon=True).start()
            self.perfil_esp = self.estado_esp = None
            self._atualizar_perfil()
            self.after(800, lambda: self._enviar_cmd("STATUS"))  # descobre o perfil selecionado
        except Exception as e:
            self._log_msg(f"Erro ao abrir {porta}: {e}")

    def _thread_serial(self):
        while self.rodando and self.ser and self.ser.is_open:
            try:
                linha = self.ser.readline().decode("utf-8", errors="replace").strip()
                if linha:
                    if linha.startswith("H,") or linha.startswith("H;"):
                        if self.cabecalho_salvo:
                            self.fila_rx.put(linha)
                            continue
                        self.cabecalho_salvo = True

                    if self.arquivo_csv:
                        # Só H/D viram dados; o resto (logs de boot, respostas "#") entra
                        # como comentário para o pandas (load_log usa comment="#").
                        dado = linha.startswith(("H,", "D,"))
                        self.arquivo_csv.write((linha if dado or linha.startswith("#") else "# " + linha) + "\n")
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
        atualizou_plot = False
        try:
            while not self.fila_rx.empty():
                raw = self.fila_rx.get_nowait()
                if not raw.startswith("D,"):
                    self._log_msg(raw)
                    st = parse_status(raw)
                    if st:
                        self.estado_esp, self.perfil_esp = st
                        self._atualizar_perfil()
                    continue

                p = raw.split(",")
                if len(p) < 25:
                    continue

                _, t_ms, state, bt, sp, ror, heater, fan, \
                hue, sat, val, L, a, b, cam_ok, \
                pops, armed, snr, event, drop, \
                roast_s, dev_s, dtr, fc_s, fault = p[:25]

                t_ms_f = float(t_ms)
                bt_f, sp_f = float(bt), float(sp)
                heater_f, fan_f = float(heater), float(fan)
                erro = sp_f - bt_f if sp_f > 0 else 0.0

                # Atualiza histórico do gráfico
                if self.t0_ms is None or t_ms_f < self.t0_ms:
                    self.t0_ms = t_ms_f
                    self.hist_t.clear()
                    self.hist_bt.clear()
                    self.hist_sp.clear()
                    self.hist_heater.clear()
                    self.hist_fan.clear()

                t_rel = (t_ms_f - self.t0_ms) / 1000.0
                self.hist_t.append(t_rel)
                self.hist_bt.append(bt_f)
                self.hist_sp.append(sp_f)
                self.hist_heater.append(heater_f)
                self.hist_fan.append(fan_f)
                atualizou_plot = True

                # Atualiza cartões
                if state != self.estado_esp:
                    saiu_de_livre = self.estado_esp in ESTADOS_LIVRES and state not in ESTADOS_LIVRES
                    self.estado_esp = state
                    if saiu_de_livre:
                        self.perfil_esp = None  # "?" até o STATUS confirmar
                    self._atualizar_perfil()
                    if saiu_de_livre:
                        # Torra iniciada (botão, START digitado ou botão BOOT): pergunta ao ESP
                        # qual perfil está rodando em vez de supor.
                        self._enviar_cmd("STATUS")
                self.lbl_estado.config(text=f"ESTADO: {state}")
                if state == "PREHEAT" and sp_f > 0:
                    self.preaq_estavel_s = self.preaq_estavel_s + 1 if abs(erro) <= PREAQ_BANDA_C else 0
                    if self.preaq_estavel_s >= PREAQ_ESTAVEL_S:
                        txt, cor = f"PRONTO PARA CARGA (estável há {self.preaq_estavel_s} s)", "#3fb950"
                    elif self.preaq_estavel_s > 0:
                        txt, cor = f"Pré-aq.: estável há {self.preaq_estavel_s}/{PREAQ_ESTAVEL_S} s — aguarde", "#d29922"
                    else:
                        txt, cor = f"Pré-aq.: BT fora de ±{PREAQ_BANDA_C:g} °C do SP — aguarde", "#d29922"
                    self.lbl_tempo.config(text=f"{txt}  |  Falha: {fault}", fg=cor)
                else:
                    self.preaq_estavel_s = 0
                    self.lbl_tempo.config(text=f"Torra: {float(roast_s):.1f} s  |  Falha: {fault}", fg="#c9d1d9")

                self.lbl_bt.config(text=f"BT: {bt_f:.2f} °C")
                self.lbl_sp_err.config(text=f"SP: {sp_f:.2f} °C   |   Erro: {erro:+.2f} °C")
                self.lbl_ror.config(text=f"RoR: {float(ror):+.2f} °C/min")
                self.lbl_atuadores.config(text=f"Resistência: {heater_f:.1f} %   |   Soprador: {fan_f:.1f} %")

                cam_ativa = (cam_ok == "1")
                # Colunas extras (firmware novo): cam_n = 0 é janela sem quadro válido,
                # com a cor anterior mantida; não é falha da câmera.
                quadro_repetido = len(p) >= 29 and p[25] == "0"
                if not cam_ativa:
                    txt, cor = "Link Câmera: SEM LEITURA HÁ 3 s (0)", "#f85149"
                elif quadro_repetido:
                    txt, cor = "Link Câmera: OK — quadro repetido", "#d29922"
                else:
                    txt, cor = "Link Câmera: OK (1)", "#3fb950"
                self.lbl_cam_ok.config(text=txt, foreground=cor)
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

            if atualizou_plot:
                self._atualizar_grafico()
        except Exception as e:
            self._log_msg(f"[WARN] Linha ignorada: {e}")
        finally:
            self.after(100, self._processar_fila)


if __name__ == "__main__":
    app = SupervisorTorrador()
    app.mainloop()