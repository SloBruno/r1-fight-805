"""Key map shared by real_runner and the dashboard."""
# key -> (remote combo, Portuguese label, group). Single source for real_runner + dashboard.
KEYMAP = {
    "1": ("R1+Up", "Soco reto", "Socos"),
    "2": ("R1+Left", "Gancho esquerdo", "Socos"),
    "3": ("R1+Right", "Gancho direito", "Socos"),
    "4": ("R1+Down", "Gancho baixo", "Socos"),
    "5": ("R1+Select", "Combo de socos retos", "Socos"),
    "6": ("R2+Select", "Combo de ataque", "Socos"),
    "7": ("R2+Up", "Chute frontal", "Chutes"),
    "8": ("R2+Left", "Chute lateral esquerdo", "Chutes"),
    "9": ("R2+Right", "Chute lateral direito", "Chutes"),
    "0": ("R2+Down", "Joelhada", "Chutes"),
    "t": ("Up", "Girar (meia-volta)", "Esquiva / defesa"),
    "j": ("Left", "Esquiva para a esquerda", "Esquiva / defesa"),
    "l": ("Right", "Esquiva para a direita", "Esquiva / defesa"),
    "k": ("Down", "Esquiva para trás", "Esquiva / defesa"),
    "x": ("X", "Bloqueio", "Esquiva / defesa"),
    "b": ("B", "Postura de boxe", "Gestos"),
    "y": ("Y", "Provocação 2 (pronto)", "Gestos"),
    "g": ("A", "Provocação 3", "Gestos"),
    "z": ("L2+Down", "Deitar de frente", "Chão"),
    "c": ("L2+Left", "Deitar de costas", "Chão"),
    "u": ("L2+Up", "Levantar (depois de deitar/cair)", "Chão"),
    "s": ("Start", "Parar o golpe atual", "Controle"),
}

FLOOR_KEYS = {"z", "c", "u"}
