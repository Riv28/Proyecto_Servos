import re

def search_tao(txt_path, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    
    pages = text.split("--- PAGE ")
    
    with open(output_path, "w", encoding="utf-8") as out:
        out.write("=== SEARCH FOR TIME CONSTANTS ===\n")
        # Search page 19, 20, 21 specifically (which is identification of plant)
        for idx, page_content in enumerate(pages):
            page_num = idx
            if page_num in [19, 20, 21]:
                out.write(f"--- CONTENT OF PAGE {page_num} ---\n")
                out.write(page_content)
                out.write("\n\n")
            elif "constante de tiempo" in page_content.lower() or "ms" in page_content.lower():
                out.write(f"--- Mentions on Page {page_num} ---\n")
                for line in page_content.splitlines():
                    if any(term in line.lower() for term in ["constante", "tau", "109", "planta", "tiempo"]):
                        out.write(f"  {line.strip()}\n")
                        
    print(f"Tao search saved to {output_path}")

if __name__ == "__main__":
    search_tao("scratch/extracted_text.txt", "scratch/tao_output.txt")
