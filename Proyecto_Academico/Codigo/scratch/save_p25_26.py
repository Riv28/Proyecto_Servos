def save_pages_25_26(txt_path, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    pages = text.split("--- PAGE ")
    with open(output_path, "w", encoding="utf-8") as out:
        for p in [25, 26]:
            if p < len(pages):
                out.write(f"=== PAGE {p} ===\n")
                out.write(pages[p])
                out.write("\n\n")

if __name__ == "__main__":
    save_pages_25_26("scratch/extracted_text.txt", "scratch/page25_26_output.txt")
