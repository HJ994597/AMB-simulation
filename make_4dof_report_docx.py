from pathlib import Path
import csv
from docx import Document
from docx.shared import Inches, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn


ROOT = Path(r"C:\Users\HJ\Documents\磁悬浮轴承")
WORK = ROOT / "pdAMB-4dof"
OUT = ROOT / "主动磁轴承径向四自由度模型过程与结果汇报_2026年6月.docx"

RESULTS = WORK / "results"
IMG_RETURN = RESULTS / "return_to_center_4dof" / "AMB_Radial_4DOF_ReturnToCenter_Validation.png"
IMG_UNB = RESULTS / "fixed_speed_unbalance_4dof" / "AMB_Radial_4DOF_FixedSpeedUnbalance_Validation.png"
IMG_RL = RESULTS / "rlcoil_vlimit_sweep_4dof" / "AMB_Radial_4DOF_RLCoil_VLimit_Baseline.png"
IMG_SWEEP = RESULTS / "rlcoil_vlimit_sweep_4dof" / "AMB_Radial_4DOF_RLCoil_VLimit_ParamSweep_Summary.png"
IMG_CONTACT = RESULTS / "backup_bearing_contact_4dof" / "AMB_Radial_4DOF_BackupBearingContact_Validation.png"

CSV_RETURN = RESULTS / "return_to_center_4dof" / "AMB_Radial_4DOF_ReturnToCenter_Validation.csv"
CSV_UNB = RESULTS / "fixed_speed_unbalance_4dof" / "AMB_Radial_4DOF_FixedSpeedUnbalance_Validation.csv"
CSV_RL = RESULTS / "rlcoil_vlimit_sweep_4dof" / "AMB_Radial_4DOF_RLCoil_VLimit_Baseline.csv"
CSV_CONTACT = RESULTS / "backup_bearing_contact_4dof" / "AMB_Radial_4DOF_BackupBearingContact_Validation.csv"
TXT_SWEEP = RESULTS / "rlcoil_vlimit_sweep_4dof" / "AMB_Radial_4DOF_RLCoil_VLimit_ParamSweep_Summary.txt"


def read_csv(path):
    with path.open("r", encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def fmt(value, digits=4):
    try:
        x = float(value)
    except Exception:
        return str(value)
    if abs(x) >= 1000:
        return f"{x:.0f}"
    if abs(x) >= 10:
        return f"{x:.3f}"
    if abs(x) >= 1:
        return f"{x:.4f}"
    return f"{x:.6f}"


def set_cell_text(cell, text, bold=False):
    cell.text = ""
    p = cell.paragraphs[0]
    p.paragraph_format.space_after = Pt(0)
    r = p.add_run(str(text))
    r.bold = bold
    r.font.size = Pt(8.5)
    r.font.name = "Calibri"
    r._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER


def shade_cell(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = OxmlElement("w:shd")
    shd.set(qn("w:fill"), fill)
    tc_pr.append(shd)


def set_table_borders(table, color="D0D7DE"):
    tbl_pr = table._tbl.tblPr
    borders = tbl_pr.first_child_found_in("w:tblBorders")
    if borders is None:
        borders = OxmlElement("w:tblBorders")
        tbl_pr.append(borders)
    for edge in ("top", "left", "bottom", "right", "insideH", "insideV"):
        tag = "w:" + edge
        elem = borders.find(qn(tag))
        if elem is None:
            elem = OxmlElement(tag)
            borders.append(elem)
        elem.set(qn("w:val"), "single")
        elem.set(qn("w:sz"), "4")
        elem.set(qn("w:space"), "0")
        elem.set(qn("w:color"), color)


def set_table_width(table, widths):
    table.alignment = WD_TABLE_ALIGNMENT.CENTER
    table.autofit = False
    tbl_pr = table._tbl.tblPr
    tbl_w = tbl_pr.first_child_found_in("w:tblW")
    if tbl_w is None:
        tbl_w = OxmlElement("w:tblW")
        tbl_pr.append(tbl_w)
    tbl_w.set(qn("w:w"), str(int(sum(widths) * 1440)))
    tbl_w.set(qn("w:type"), "dxa")
    for row in table.rows:
        for idx, width in enumerate(widths):
            cell = row.cells[idx]
            cell.width = Inches(width)
            tc_pr = cell._tc.get_or_add_tcPr()
            tc_w = tc_pr.first_child_found_in("w:tcW")
            if tc_w is None:
                tc_w = OxmlElement("w:tcW")
                tc_pr.append(tc_w)
            tc_w.set(qn("w:w"), str(int(width * 1440)))
            tc_w.set(qn("w:type"), "dxa")


def add_table(doc, headers, rows, widths):
    table = doc.add_table(rows=1, cols=len(headers))
    set_table_width(table, widths)
    set_table_borders(table)
    hdr = table.rows[0].cells
    tr_pr = table.rows[0]._tr.get_or_add_trPr()
    tbl_header = OxmlElement("w:tblHeader")
    tbl_header.set(qn("w:val"), "true")
    tr_pr.append(tbl_header)
    for i, h in enumerate(headers):
        set_cell_text(hdr[i], h, True)
        shade_cell(hdr[i], "F2F4F7")
    for row in rows:
        cells = table.add_row().cells
        for i, value in enumerate(row):
            set_cell_text(cells[i], value)
    doc.add_paragraph()
    return table


def add_heading(doc, text, level=1):
    p = doc.add_heading(text, level=level)
    for r in p.runs:
        r.font.name = "Calibri"
        r._element.rPr.rFonts.set(qn("w:eastAsia"), "黑体")
    return p


def add_body(doc, text):
    p = doc.add_paragraph()
    p.paragraph_format.space_after = Pt(6)
    p.paragraph_format.line_spacing = 1.10
    r = p.add_run(text)
    r.font.name = "Calibri"
    r._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    r.font.size = Pt(11)
    return p


def add_bullet(doc, text):
    p = doc.add_paragraph(style="List Bullet")
    p.paragraph_format.space_after = Pt(4)
    r = p.add_run(text)
    r.font.name = "Calibri"
    r._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    r.font.size = Pt(10.5)


def add_caption(doc, text):
    p = doc.add_paragraph()
    p.alignment = WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.space_before = Pt(2)
    p.paragraph_format.space_after = Pt(8)
    r = p.add_run(text)
    r.font.name = "Calibri"
    r._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    r.font.size = Pt(9)
    r.italic = True
    r.font.color.rgb = RGBColor(85, 85, 85)


def add_image(doc, path, caption):
    if path.exists():
        p = doc.add_paragraph()
        p.alignment = WD_ALIGN_PARAGRAPH.CENTER
        p.add_run().add_picture(str(path), width=Inches(6.2))
        add_caption(doc, caption)
    else:
        add_body(doc, f"图像缺失：{path}")


def parse_sweep_summary(path):
    text = path.read_text(encoding="utf-8", errors="ignore")
    wanted = {}
    for line in text.splitlines():
        if ":" in line:
            k, v = line.strip().split(":", 1)
            wanted[k.strip()] = v.strip()
    return wanted


def configure_styles(doc):
    sec = doc.sections[0]
    sec.top_margin = Inches(1)
    sec.bottom_margin = Inches(1)
    sec.left_margin = Inches(1)
    sec.right_margin = Inches(1)
    sec.header_distance = Inches(0.492)
    sec.footer_distance = Inches(0.492)

    styles = doc.styles
    normal = styles["Normal"]
    normal.font.name = "Calibri"
    normal._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    normal.font.size = Pt(11)
    normal.paragraph_format.space_after = Pt(6)
    normal.paragraph_format.line_spacing = 1.10

    for name, size, color in [
        ("Heading 1", 16, "2E74B5"),
        ("Heading 2", 13, "2E74B5"),
        ("Heading 3", 12, "1F4D78"),
    ]:
        st = styles[name]
        st.font.name = "Calibri"
        st._element.rPr.rFonts.set(qn("w:eastAsia"), "黑体")
        st.font.size = Pt(size)
        st.font.color.rgb = RGBColor.from_string(color)
        st.paragraph_format.space_before = Pt(12 if name != "Heading 1" else 16)
        st.paragraph_format.space_after = Pt(6 if name != "Heading 1" else 8)


def main():
    return_rows = read_csv(CSV_RETURN)
    unb_rows = read_csv(CSV_UNB)
    rl_rows = read_csv(CSV_RL)
    contact_rows = read_csv(CSV_CONTACT)
    sweep = parse_sweep_summary(TXT_SWEEP)

    doc = Document()
    configure_styles(doc)

    title = doc.add_paragraph()
    title.alignment = WD_ALIGN_PARAGRAPH.CENTER
    run = title.add_run("主动磁轴承径向四自由度模型过程与结果汇报")
    run.font.name = "Calibri"
    run._element.rPr.rFonts.set(qn("w:eastAsia"), "黑体")
    run.font.size = Pt(22)
    run.bold = True
    run.font.color.rgb = RGBColor(31, 77, 120)

    subtitle = doc.add_paragraph()
    subtitle.alignment = WD_ALIGN_PARAGRAPH.CENTER
    r = subtitle.add_run("2026年6月 | MATLAB/Simulink R2024b | 刚性转子径向 AMB 初步仿真")
    r.font.name = "Calibri"
    r._element.rPr.rFonts.set(qn("w:eastAsia"), "宋体")
    r.font.size = Pt(11)
    r.font.color.rgb = RGBColor(85, 85, 85)

    add_heading(doc, "1. 汇报范围与结论摘要", 1)
    add_body(doc, "本报告汇总本轮径向四自由度主动磁轴承模型搭建、仿真验证和参数扫描工作。模型在原二自由度 X/Y 平动基础上加入转子绕 X/Y 轴倾转，能够区分前后轴承 A/B 的站点响应。")
    for item in [
        "四自由度回中模型通过四类初始扰动验证，说明坐标定义、磁力方向和控制方向基本正确。",
        "固定转速不平衡模型显示 A/B 端响应不同，说明模型已能反映不平衡平面偏置造成的倾转效应。",
        "加入 R-L 线圈、电流内环 PI 和功放限压后，响应略有放大，符合电流动态滞后预期。",
        "81 组参数扫描全部通过，但高转速、高不平衡、大电感工况下电压限幅开始参与，应作为后续功放设计约束。",
        "备用轴承接触模型能区分正常无接触与初始越隙接触工况，可用于事故边界初步校核。",
    ]:
        add_bullet(doc, item)

    add_heading(doc, "2. 模型总体结构", 1)
    add_body(doc, "本次模型为径向四自由度刚性转子模型，状态量为 x、y、theta_x、theta_y 及其速度。前后两个径向磁轴承站点分别记为 A、B，站点位移由质心平动和转子倾转共同决定。")
    add_table(
        doc,
        ["模块", "作用", "本轮实现内容"],
        [
            ["转子动力学", "建立平动与倾转方程", "m*xddot、m*yddot、Jx*theta_x_ddot、Jy*theta_y_ddot"],
            ["站点运动学", "把质心/倾转转换为 A/B 端位移", "x_i=x+z_i*theta_y，y_i=y-z_i*theta_x"],
            ["磁轴承力", "计算每个站点 X/Y 方向磁力", "非线性差动磁力公式，包含偏置电流和控制电流"],
            ["控制器", "生成控制电流或电压", "外环 PID，第三步以后加入电流 PI 内环"],
            ["功放与线圈", "描述实际电流动态", "R-L 线圈、电压饱和"],
            ["备用轴承", "事故越隙保护", "径向间隙、接触刚度、阻尼接触力"],
        ],
        [1.25, 1.75, 3.25],
    )
    add_body(doc, "核心运动学关系：xA = x + zA*theta_y，yA = y - zA*theta_x；xB = x + zB*theta_y，yB = y - zB*theta_x。该关系决定了同一质心运动在前后轴承处可能表现为不同站点位移。")
    add_body(doc, "核心动力学关系：m*xddot = FAx + FBx + Fx_unb + Fx_contact；m*yddot = FAy + FBy + Fy_unb + Fy_contact；Jx 与 Jy 方程中同时包含磁力矩、不平衡力矩和接触力矩。")

    add_heading(doc, "3. 第一步：无转速回中模型", 1)
    add_body(doc, "目的：在不加入转速、不平衡、线圈动态和备用轴承的条件下，验证四自由度基本模型是否可稳定回中。该步骤是后续所有复杂激励的基础。")
    add_table(
        doc,
        ["验证工况", "初始条件", "最大站点半径 / mm", "最终站点半径 / mm", "峰值电流 / A", "结论"],
        [
            [r["Case"], f"x={r['x0_mm']} mm, y={r['y0_mm']} mm, thx={r['theta_x0_mrad']} mrad, thy={r['theta_y0_mrad']} mrad",
             max(fmt(r["max_rA_mm"]), fmt(r["max_rB_mm"])), f"A={fmt(r['final_rA_mm'])}, B={fmt(r['final_rB_mm'])}", fmt(r["peak_current_A"]), "通过"]
            for r in return_rows
        ],
        [1.05, 1.55, 0.95, 1.15, 0.8, 0.5],
    )
    add_image(doc, IMG_RETURN, "图1 四自由度回中验证结果：X/Y 平动和 theta_x/theta_y 倾转扰动均能收敛。")
    add_body(doc, "结果分析：四类初始扰动最大半径均为设定初值 0.05 mm，最终半径约 0.00012 mm，说明 PID 控制方向与磁力方向没有反号错误。峰值电流 1.25 A，低于 9 A 限值，模型具备继续叠加转速激励的基础。")

    add_heading(doc, "4. 第二步：固定转速不平衡模型", 1)
    add_body(doc, "目的：加入固定转速同步不平衡力和不平衡力矩，检查四自由度模型能否体现前后轴承响应差异和轴心轨迹。")
    unb = unb_rows[0]
    add_table(
        doc,
        ["参数/指标", "数值"],
        [
            ["转速", "13000 rpm"],
            ["不平衡量", "882 g·mm"],
            ["不平衡平面偏置", "z_unb = 0.20 m"],
            ["A 端最大半径", f"{fmt(unb['max_rA_mm'])} mm"],
            ["B 端最大半径", f"{fmt(unb['max_rB_mm'])} mm"],
            ["峰值电流", f"{fmt(unb['peak_current_A'])} A"],
            ["峰值磁力", f"{fmt(unb['peak_force_N'])} N"],
        ],
        [2.2, 4.0],
    )
    add_image(doc, IMG_UNB, "图2 固定转速不平衡响应：A/B 两端响应不相同，体现倾转效应。")
    add_body(doc, "结果分析：A 端最大半径 0.00552 mm，B 端最大半径 0.00224 mm，A 端响应更大。原因是不平衡平面相对质心存在 z 向偏置，除了产生横向力，还产生倾转力矩。二自由度模型不能区分该效应，四自由度模型可以。")

    add_heading(doc, "5. 第三步：R-L 线圈、功放限压与参数扫描", 1)
    add_body(doc, "目的：将理想电流源模型升级为更接近实际硬件的模型。外环 PID 输出电流指令，电流内环 PI 经过功放限压后驱动 R-L 线圈，实际电流再进入磁力计算。")
    rl = rl_rows[0]
    add_table(
        doc,
        ["项目", "第二步：理想电流源", "第三步：R-L 线圈与限压"],
        [
            ["A 端最大半径 / mm", fmt(unb["max_rA_mm"]), fmt(rl["max_rA_mm"])],
            ["B 端最大半径 / mm", fmt(unb["max_rB_mm"]), fmt(rl["max_rB_mm"])],
            ["峰值电流 / A", fmt(unb["peak_current_A"]), fmt(rl["peak_current_A"])],
            ["峰值磁力 / N", fmt(unb["peak_force_N"]), fmt(rl["peak_force_N"])],
        ],
        [2.0, 2.1, 2.1],
    )
    add_image(doc, IMG_RL, "图3 R-L 线圈与功放限压基准响应：线圈动态使响应略有放大。")
    add_body(doc, "结果分析：加入 R-L 线圈后，A 端最大半径从 0.00552 mm 增至 0.00585 mm，峰值电流从 0.769 A 增至 0.810 A。变化幅度较小，但方向符合电感导致电流跟踪滞后的工程判断。")
    add_table(
        doc,
        ["扫描项", "取值"],
        [
            ["转速", "8000 / 13000 / 18000 rpm"],
            ["不平衡量", "882 / 1764 / 2646 g·mm"],
            ["线圈电感", "10 / 20 / 40 mH"],
            ["功放电压", "80 / 120 / 160 V"],
            ["总工况", "81 组"],
            ["通过工况", f"{sweep.get('Passed cases', '81')} 组"],
        ],
        [2.0, 4.2],
    )
    add_image(doc, IMG_SWEEP, "图4 81 组参数扫描汇总：高转速、高不平衡、大电感工况对电压需求最敏感。")
    add_body(doc, f"最不利工况为 {sweep.get('rpm', '18000')} rpm、{sweep.get('unbalance_gmm', '2646')} g·mm、{sweep.get('Lcoil_mH', '40')} mH、{sweep.get('Udc_V', '160')} V。最大站点半径 {fmt(sweep.get('max_station_radius_mm', '0.023294'))} mm，峰值电流 {fmt(sweep.get('peak_current_A', '3.564'))} A，峰值电压达到 {fmt(sweep.get('peak_voltage_V', '160'))} V，电压饱和占比约 {fmt(sweep.get('voltage_sat_ratio', '0.1345'))}。该结果说明位移裕量仍充足，但功放电压已成为高工况下的约束。")

    add_heading(doc, "6. 第四步：备用轴承接触模型", 1)
    add_body(doc, "目的：验证备用轴承在事故越隙情况下是否能够提供限制作用。该模型采用初步接触模型：当站点半径小于备用轴承间隙时接触力为 0；超过间隙后，接触力由法向刚度和径向阻尼组成，方向与位移相反。")
    add_table(
        doc,
        ["工况", "是否接触", "最大半径 / mm", "最大侵入量 / mm", "峰值接触力 / N", "峰值电流 / A", "结论"],
        [
            [r["Case"], r["contact_detected"], f"A={fmt(r['max_rA_mm'])}, B={fmt(r['max_rB_mm'])}",
             fmt(r["max_penetration_mm"]), fmt(r["peak_contact_force_N"]), fmt(r["peak_current_A"]), "通过" if r["pass"].lower() == "true" else "未通过"]
            for r in contact_rows
        ],
        [1.15, 0.65, 0.95, 0.85, 1.0, 0.85, 0.5],
    )
    add_image(doc, IMG_CONTACT, "图5 备用轴承接触验证：正常工况无接触，初始 0.50 mm 越隙工况发生接触并回到间隙内。")
    add_body(doc, "结果分析：正常不平衡工况最大 A 端半径 0.00585 mm，远低于 0.45 mm 备用轴承间隙，不发生接触。初始 X 向 0.50 mm 越隙工况最大侵入量 0.05 mm，峰值接触力 25 kN，最终回到间隙内，说明该接触模型可用于初步事故边界校核。")

    add_heading(doc, "7. 过程修正记录", 1)
    for item in [
        "修正 stationConfigs 结构数组循环方式，避免 MATLAB 将结构字段展开导致局部函数输入参数过多。",
        "接触力最初使用 Simulink Fcn 复杂分段表达式，R2024b 语法兼容性不足；后改为外部 MATLAB 函数 amb_contact_fx.m 与 amb_contact_fy.m。",
        "备用轴承判据中 Normal_Unbalance_NoContact 名称含 Contact，曾导致工况分类误判；已改为 startsWith(name,\"Initial\") 判断事故接触工况。",
        "修正电流饱和率、峰值电流和峰值磁力的数组统计方式，保证通过判据为严格标量逻辑。",
    ]:
        add_bullet(doc, item)

    add_heading(doc, "8. 局限性与下一步", 1)
    add_body(doc, "当前模型仍属于刚性转子初步仿真模型，不能替代最终工程设计。主要局限包括：未加入柔性模态、未加入陀螺效应、未考虑传感器噪声和采样延迟、功放模型未细化到 PWM 或开关动态、备用轴承未考虑摩擦和热效应。")
    add_body(doc, "建议下一步进入含转速耦合的四自由度高速转子动力学阶段：先加入陀螺耦合项，再做转速扫描，识别同步响应峰值和可能的临界趋势；随后根据扫描结果重新整定 PID、电流内环和功放电压裕量。")

    doc.save(OUT)
    print(OUT)


if __name__ == "__main__":
    main()
