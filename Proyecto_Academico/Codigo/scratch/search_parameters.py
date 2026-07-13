import re

def search_parameters(txt_path, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    
    pages = text.split("--- PAGE ")
    
    with open(output_path, "w", encoding="utf-8") as out:
        out.write("=== SEARCH FOR PARAMETERS ===\n")
        # Search page 6 specifically (which is physical parameters)
        for idx, page_content in enumerate(pages):
            page_num = idx
            if page_num == 6:
                out.write(f"--- CONTENT OF PAGE {page_num} ---\n")
                out.write(page_content)
                out.write("\n\n")
            elif page_num == 7:
                out.write(f"--- CONTENT OF PAGE {page_num} ---\n")
                out.write(page_content)
                out.write("\n\n")
            elif "m1" in page_content or "m2" in page_content or "lc1" in page_content or "lc2" in page_content:
                out.write(f"--- Mentions of parameters on Page {page_num} ---\n")
                for line in page_content.splitlines():
                    if any(p in line for p in ["m1", "m2", "lc1", "lc2", "l1", "l2"]):
                        out.write(f"  {line.strip()}\n")
                        
    print(f"Parameters search saved to {output_path}")

if __name__ == "__main__":
    search_parameters("scratch/extracted_text.txt", "scratch/parameters_output.txt")
