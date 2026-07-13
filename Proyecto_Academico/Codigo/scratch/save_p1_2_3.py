def save_pages_1_2_3(txt_path, output_path):
    with open(txt_path, "r", encoding="utf-8") as f:
        text = f.read()
    pages = text.split("--- PAGE ")
    with open(output_path, "w", encoding="utf-8") as out:
        for p in [1, 2, 3]:
            if p < len(pages):
                out.write(f"=== PAGE {p} ===\n")
                out.write(pages[p])
                out.write("\n\n")

if __name__ == "__main__":
    save_pages_1_2_3("scratch/extracted_text.txt", "scratch/page1_2_3_output.txt")
