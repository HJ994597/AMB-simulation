from pathlib import Path
from PIL import Image, ImageDraw, ImageFont


OUT_DIR = Path(r"C:\Users\HJ\Documents\磁悬浮轴承\二自由度AMB模型拆解图_2026年6月")
OUT_DIR.mkdir(exist_ok=True)

FONT = r"C:\Windows\Fonts\msyh.ttc"
FONT_BOLD = r"C:\Windows\Fonts\msyhbd.ttc"


def font(size, bold=False):
    return ImageFont.truetype(FONT_BOLD if bold else FONT, size)


COLORS = {
    "bg": (255, 255, 255),
    "ink": (33, 37, 41),
    "muted": (90, 100, 110),
    "blue": (41, 98, 180),
    "light_blue": (232, 240, 255),
    "orange": (222, 112, 42),
    "light_orange": (255, 240, 226),
    "green": (44, 130, 92),
    "light_green": (228, 246, 236),
    "red": (180, 55, 55),
    "light_red": (255, 235, 235),
    "gray": (222, 226, 230),
    "light_gray": (248, 249, 250),
    "purple": (104, 76, 160),
    "light_purple": (242, 238, 250),
}


def draw_arrow(draw, p1, p2, color=None, width=3):
    color = color or COLORS["ink"]
    draw.line([p1, p2], fill=color, width=width)
    x1, y1 = p1
    x2, y2 = p2
    import math
    ang = math.atan2(y2 - y1, x2 - x1)
    L = 12
    a1 = ang + math.pi * 0.82
    a2 = ang - math.pi * 0.82
    pts = [
        (x2, y2),
        (x2 + L * math.cos(a1), y2 + L * math.sin(a1)),
        (x2 + L * math.cos(a2), y2 + L * math.sin(a2)),
    ]
    draw.polygon(pts, fill=color)


def box(draw, xy, title, body=None, fill=None, outline=None, title_color=None):
    fill = fill or COLORS["light_gray"]
    outline = outline or COLORS["gray"]
    x1, y1, x2, y2 = xy
    draw.rounded_rectangle(xy, radius=10, fill=fill, outline=outline, width=2)
    draw.text((x1 + 16, y1 + 12), title, fill=title_color or COLORS["ink"], font=font(24, True))
    if body:
        y = y1 + 52
        for line in body:
            draw.text((x1 + 16, y), line, fill=COLORS["ink"], font=font(18))
            y += 28


def title(draw, text, subtitle=None):
    draw.text((40, 24), text, fill=COLORS["blue"], font=font(34, True))
    if subtitle:
        draw.text((42, 70), subtitle, fill=COLORS["muted"], font=font(19))


def save(img, name):
    path = OUT_DIR / name
    img.save(path)
    print(path)


def canvas():
    return Image.new("RGB", (1400, 820), COLORS["bg"])


def fig1_reference_error():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "1 参考值与位置误差", "作用：把目标中心位置与实际位移比较，得到控制器输入。")
    box(d, (70, 210, 310, 345), "参考值", ["x_ref = 0", "y_ref = 0", "目标：回到中心"], COLORS["light_blue"], COLORS["blue"])
    box(d, (520, 210, 790, 345), "误差计算", ["e_x = x_ref - x", "e_y = y_ref - y"], COLORS["light_orange"], COLORS["orange"])
    box(d, (990, 210, 1260, 345), "实际位移反馈", ["x_radial", "y_radial", "由积分器输出"], COLORS["light_green"], COLORS["green"])
    draw_arrow(d, (310, 275), (520, 275), COLORS["blue"])
    draw_arrow(d, (990, 275), (790, 275), COLORS["green"])
    box(d, (380, 500, 1020, 660), "工程含义", [
        "如果 x > 0 且 x_ref = 0，则 e_x < 0。",
        "控制器据此产生反向电流，使磁力把转子拉回中心。",
        "该部分决定闭环控制方向是否正确。"
    ], COLORS["light_gray"], COLORS["gray"])
    save(img, "01_参考值与位置误差.png")


def fig2_outer_pid():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "2 外环 PID 位移控制器", "作用：根据位置误差和速度反馈生成控制电流指令。")
    box(d, (50, 230, 260, 360), "位置误差 e", ["来自 x/y error"], COLORS["light_blue"], COLORS["blue"])
    box(d, (410, 115, 650, 235), "比例 Kp", ["Kp·e", "提供回中刚度"], COLORS["light_orange"], COLORS["orange"])
    box(d, (410, 285, 650, 405), "积分 Ki", ["Ki·∫e dt", "消除静差"], COLORS["light_orange"], COLORS["orange"])
    box(d, (410, 455, 650, 575), "微分 Kd", ["-Kd·速度", "提供阻尼"], COLORS["light_orange"], COLORS["orange"])
    box(d, (830, 285, 1110, 405), "电流指令 i_ref", ["三项求和", "再进入电流限幅"], COLORS["light_green"], COLORS["green"])
    draw_arrow(d, (260, 295), (410, 175), COLORS["blue"])
    draw_arrow(d, (260, 295), (410, 345), COLORS["blue"])
    draw_arrow(d, (260, 295), (410, 515), COLORS["blue"])
    draw_arrow(d, (650, 175), (830, 315), COLORS["orange"])
    draw_arrow(d, (650, 345), (830, 345), COLORS["orange"])
    draw_arrow(d, (650, 515), (830, 375), COLORS["orange"])
    box(d, (80, 635, 1260, 735), "控制逻辑", [
        "i_ref = Kp·(位置误差) + Ki·∫(位置误差)dt - Kd·(速度)。Kp 管回中，Kd 管阻尼，Ki 管静差。"
    ], COLORS["light_gray"], COLORS["gray"])
    save(img, "02_外环PID位移控制器.png")


def fig3_current_loop_coil():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "3 电流内环、功放限压与 R-L 线圈", "作用：把电流指令变成实际线圈电流，反映硬件动态。")
    box(d, (40, 250, 230, 360), "电流指令", ["i_ref"], COLORS["light_blue"], COLORS["blue"])
    box(d, (320, 250, 520, 360), "电流误差", ["i_err = i_ref - i"], COLORS["light_orange"], COLORS["orange"])
    box(d, (610, 160, 830, 280), "电流 PI", ["Kp_cur·i_err", "Ki_cur·∫i_err"], COLORS["light_orange"], COLORS["orange"])
    box(d, (610, 420, 830, 540), "功放限压", ["-Udc ≤ u ≤ Udc"], COLORS["light_red"], COLORS["red"])
    box(d, (950, 250, 1230, 380), "R-L 线圈", ["L·di/dt = u - R·i", "输出实际电流 i_actual"], COLORS["light_green"], COLORS["green"])
    draw_arrow(d, (230, 305), (320, 305), COLORS["blue"])
    draw_arrow(d, (520, 305), (610, 220), COLORS["orange"])
    draw_arrow(d, (720, 280), (720, 420), COLORS["orange"])
    draw_arrow(d, (830, 480), (950, 315), COLORS["red"])
    draw_arrow(d, (1230, 315), (1320, 315), COLORS["green"])
    d.text((1240, 280), "送入磁力计算", fill=COLORS["green"], font=font(20, True))
    draw_arrow(d, (1090, 380), (1090, 610), COLORS["green"])
    draw_arrow(d, (1090, 610), (410, 610), COLORS["green"])
    draw_arrow(d, (410, 610), (410, 360), COLORS["green"])
    d.text((535, 620), "实际电流反馈", fill=COLORS["green"], font=font(19))
    save(img, "03_电流内环功放限压与RL线圈.png")


def fig4_amb_force_dynamics():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "4 AMB 磁力计算与转子动力学", "作用：根据实际电流和位移计算磁力，再由合力得到位移响应。")
    box(d, (40, 220, 260, 355), "输入", ["实际电流 i", "位移 x 或 y"], COLORS["light_blue"], COLORS["blue"])
    box(d, (390, 195, 730, 385), "非线性磁力", [
        "F = K[(i0+ic)^2/(g0-q)^2",
        "    -(i0-ic)^2/(g0+q)^2]",
        "体现电流平方和气隙非线性"
    ], COLORS["light_orange"], COLORS["orange"])
    box(d, (850, 130, 1140, 250), "合力求和", ["F_total = F_AMB", "+ F_unbalance", "+ F_contact"], COLORS["light_purple"], COLORS["purple"])
    box(d, (850, 330, 1140, 455), "动力学", ["a = F_total / m", "加速度 → 速度 → 位移"], COLORS["light_green"], COLORS["green"])
    box(d, (850, 555, 1140, 675), "反馈", ["位移反馈到误差", "速度反馈到 Kd"], COLORS["light_gray"], COLORS["gray"])
    draw_arrow(d, (260, 285), (390, 285), COLORS["blue"])
    draw_arrow(d, (730, 285), (850, 190), COLORS["orange"])
    draw_arrow(d, (995, 250), (995, 330), COLORS["purple"])
    draw_arrow(d, (995, 455), (995, 555), COLORS["green"])
    draw_arrow(d, (850, 615), (170, 615), COLORS["gray"])
    draw_arrow(d, (170, 615), (170, 355), COLORS["gray"])
    save(img, "04_AMB磁力与转子动力学.png")


def fig5_unbalance_contact():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "5 不平衡力与备用轴承接触", "作用：模拟运行扰动和越隙保护，是回中模型后续扩展的关键。")
    box(d, (60, 160, 470, 330), "旋转不平衡力", [
        "Fx = U·ω²·cos(ωt)",
        "Fy = U·ω²·sin(ωt)",
        "用于模拟高速转子质量偏心"
    ], COLORS["light_orange"], COLORS["orange"])
    box(d, (60, 465, 470, 640), "备用轴承接触", [
        "r = sqrt(x² + y²)",
        "r < clearance：无接触",
        "r ≥ clearance：产生接触力"
    ], COLORS["light_red"], COLORS["red"])
    box(d, (770, 285, 1160, 505), "进入合力方程", [
        "Fx_total = Fx_AMB + Fx_unb + Fx_contact",
        "Fy_total = Fy_AMB + Fy_unb + Fy_contact",
        "正常运行：接触力应为 0",
        "事故越隙：接触力把转子推回"
    ], COLORS["light_green"], COLORS["green"])
    draw_arrow(d, (470, 245), (770, 350), COLORS["orange"])
    draw_arrow(d, (470, 555), (770, 440), COLORS["red"])
    # small cross-section
    cx, cy = 1090, 610
    d.ellipse((cx-95, cy-95, cx+95, cy+95), outline=COLORS["red"], width=3)
    d.ellipse((cx-60, cy-60, cx+60, cy+60), outline=COLORS["blue"], width=3)
    d.ellipse((cx-18, cy-18, cx+18, cy+18), fill=COLORS["orange"], outline=COLORS["ink"])
    d.line((cx-120, cy, cx+120, cy), fill=COLORS["gray"], width=2)
    d.line((cx, cy-120, cx, cy+120), fill=COLORS["gray"], width=2)
    d.text((960, 725), "截面示意：内圈为转子，外虚拟边界为备用轴承间隙", fill=COLORS["muted"], font=font(16))
    save(img, "05_不平衡力与备用轴承接触.png")


def fig6_output_analysis():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "6 输出监测与结果分析", "作用：把仿真信号送到 MATLAB 工作区，用于画图、判据和报告。")
    box(d, (55, 160, 360, 330), "To Workspace 输出", [
        "x_radial, y_radial",
        "xdot, ydot",
        "ix, iy",
        "Fx, Fy",
        "radius, contact force"
    ], COLORS["light_blue"], COLORS["blue"])
    box(d, (520, 120, 820, 260), "响应图", ["位移曲线", "速度曲线", "电流曲线", "磁力曲线"], COLORS["light_orange"], COLORS["orange"])
    box(d, (520, 330, 820, 470), "轨迹图", ["x-y 轴心轨迹", "判断是否回中", "判断是否发散"], COLORS["light_green"], COLORS["green"])
    box(d, (520, 540, 820, 680), "验收指标", ["最大半径", "最终半径", "峰值电流", "电压饱和率", "接触时间"], COLORS["light_purple"], COLORS["purple"])
    box(d, (980, 285, 1260, 505), "工程判断", [
        "是否稳定回中",
        "是否接近预警半径",
        "是否接触备用轴承",
        "功放/电流是否有裕量"
    ], COLORS["light_gray"], COLORS["gray"])
    draw_arrow(d, (360, 245), (520, 190), COLORS["blue"])
    draw_arrow(d, (360, 245), (520, 400), COLORS["blue"])
    draw_arrow(d, (360, 245), (520, 610), COLORS["blue"])
    draw_arrow(d, (820, 190), (980, 345), COLORS["orange"])
    draw_arrow(d, (820, 400), (980, 395), COLORS["green"])
    draw_arrow(d, (820, 610), (980, 455), COLORS["purple"])
    save(img, "06_输出监测与结果分析.png")


def fig0_overview():
    img = canvas()
    d = ImageDraw.Draw(img)
    title(d, "径向二自由度 AMB 模型拆解总览", "信号主链路：参考中心 → 控制器 → 功放/线圈 → 磁力 → 转子动力学 → 位移反馈。")
    blocks = [
        ((50, 245, 210, 355), "参考\nx_ref,y_ref", COLORS["light_blue"], COLORS["blue"]),
        ((280, 245, 460, 355), "误差\nref - position", COLORS["light_orange"], COLORS["orange"]),
        ((530, 245, 710, 355), "外环 PID\n电流指令", COLORS["light_orange"], COLORS["orange"]),
        ((780, 245, 980, 355), "电流内环\n功放/R-L", COLORS["light_green"], COLORS["green"]),
        ((1050, 245, 1230, 355), "AMB 磁力\nF_AMB", COLORS["light_purple"], COLORS["purple"]),
    ]
    for xy, txt, fill, outline in blocks:
        box(d, xy, txt, [], fill, outline)
    for x in [210, 460, 710, 980]:
        draw_arrow(d, (x, 300), (x+70, 300), COLORS["ink"])
    box(d, (530, 520, 870, 650), "转子动力学", ["F_total / m → a → v → x,y"], COLORS["light_gray"], COLORS["gray"])
    draw_arrow(d, (1140, 355), (700, 520), COLORS["purple"])
    draw_arrow(d, (530, 585), (150, 585), COLORS["gray"])
    draw_arrow(d, (150, 585), (150, 355), COLORS["gray"])
    box(d, (930, 520, 1240, 650), "外部力", ["不平衡力", "备用轴承接触力"], COLORS["light_red"], COLORS["red"])
    draw_arrow(d, (930, 585), (870, 585), COLORS["red"])
    save(img, "00_二自由度AMB模型拆解总览.png")


if __name__ == "__main__":
    fig0_overview()
    fig1_reference_error()
    fig2_outer_pid()
    fig3_current_loop_coil()
    fig4_amb_force_dynamics()
    fig5_unbalance_contact()
    fig6_output_analysis()
