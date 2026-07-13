import re
import sys

def analyze_structure(txt_path, out_summary_path):
    # Reconfigure stdout to use utf-8 if possible
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

    with open(txt_path, "r", encoding="utf-8") as f:
        content = f.read()
    
    lines = content.splitlines()
    
    page = 0
    pages_dict = {}
    current_page_text = []
    
    headings = []
    figures_found = []
    tables_found = []
    equations_found = []
    
    for line in lines:
        if line.startswith("--- PAGE "):
            if page > 0:
                pages_dict[page] = current_page_text
            m = re.match(r"--- PAGE (\d+) ---", line)
            page = int(m.group(1))
            current_page_text = []
        else:
            current_page_text.append(line)
            stripped = line.strip()
            if stripped:
                if re.match(r'^([I|V|X|L|C]+|\d+(\.\d+)*)\.?\s+[A-ZÁÉÍÓÚÑa-záéíóúñ]', stripped):
                    if len(stripped) < 120:
                        headings.append((page, stripped))
                elif stripped.upper() in ["RESUMEN", "ABSTRACT", "INTRODUCCIÓN", "CONCLUSIONES", "BIBLIOGRAFÍA", "REFERENCIAS", "ANEXOS", "INDICE", "ÍNDICE", "AGRADECIMIENTOS"]:
                    headings.append((page, stripped))
                
                # Check for Figures, Tables, Equations
                if "figura" in stripped.lower() or "fig." in stripped.lower() or "imagen" in stripped.lower():
                    figures_found.append((page, stripped))
                if "tabla" in stripped.lower() or "tab." in stripped.lower():
                    tables_found.append((page, stripped))
                if "ecuación" in stripped.lower() or "ecuacion" in stripped.lower() or "ec." in stripped.lower():
                    equations_found.append((page, stripped))
                    
    if page > 0:
        pages_dict[page] = current_page_text
        
    with open(out_summary_path, "w", encoding="utf-8") as out:
        out.write(f"Total lines: {len(lines)}\n")
        out.write(f"Number of pages: {len(pages_dict)}\n\n")
        out.write("--- HEADINGS DETECTED ---\n")
        for p, h in headings:
            out.write(f"Page {p:02d}: {h}\n")
            
        out.write(f"\nTotal figure mentions: {len(figures_found)}\n")
        out.write(f"Total table mentions: {len(tables_found)}\n")
        out.write(f"Total equation mentions: {len(equations_found)}\n")
        
    print(f"Summary written to {out_summary_path}")

if __name__ == "__main__":
    analyze_structure("scratch/extracted_text.txt", "scratch/headings_summary.txt")
