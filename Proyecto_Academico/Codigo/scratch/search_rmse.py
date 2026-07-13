import re

def search_rmse(txt_path, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    
    pages = text.split("--- PAGE ")
    
    with open(output_path, "w", encoding="utf-8") as out:
        out.write("=== SEARCH FOR RMSE IN REPORT ===\n")
        # Search page 29, 30, 31 specifically (which is results and validation)
        for idx, page_content in enumerate(pages):
            page_num = idx
            if page_num in [29, 30, 31]:
                out.write(f"--- CONTENT OF PAGE {page_num} ---\n")
                out.write(page_content)
                out.write("\n\n")
            elif "rmse" in page_content.lower():
                out.write(f"--- Mentions on Page {page_num} ---\n")
                for line in page_content.splitlines():
                    if any(term in line.lower() for term in ["rmse", "error", "desviaci"]):
                        out.write(f"  {line.strip()}\n")
                        
    print(f"RMSE search saved to {output_path}")

if __name__ == "__main__":
    search_rmse("scratch/extracted_text.txt", "scratch/rmse_output.txt")
