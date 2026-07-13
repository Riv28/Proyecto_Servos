def save_page_content(txt_path, page_num, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    pages = text.split("--- PAGE ")
    with open(output_path, "w", encoding="utf-8") as out:
        if page_num < len(pages):
            out.write(f"=== PAGE {page_num} ===\n")
            out.write(pages[page_num])
        else:
            out.write("Page out of range\n")

if __name__ == "__main__":
    save_page_content("scratch/extracted_text.txt", 12, "scratch/page12_output.txt")
