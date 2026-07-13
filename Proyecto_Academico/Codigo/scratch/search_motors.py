import re
import sys

def search_motors(txt_path, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    
    pages = text.split("--- PAGE ")
    
    with open(output_path, "w", encoding="utf-8") as out:
        out.write("=== SEARCH RESULTS FOR MOTORS ===\n")
        for idx, page_content in enumerate(pages):
            page_num = idx
            if page_num == 0:
                continue
                
            for line in page_content.splitlines():
                if any(term in line.lower() for term in ["my36gp", "jgb37", "motor", "fricci"]):
                    out.write(f"P. {page_num}: {line.strip()}\n")
                    
    print(f"Search results saved to {output_path}")

if __name__ == "__main__":
    search_motors("scratch/extracted_text.txt", "scratch/search_motors_output.txt")
