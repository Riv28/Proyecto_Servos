import pypdf

def extract_text_from_pdf(pdf_path, txt_path):
    reader = pypdf.PdfReader(pdf_path)
    total_pages = len(reader.pages)
    print(f"Total pages: {total_pages}")
    
    with open(txt_path, "w", encoding="utf-8") as f:
        for idx, page in enumerate(reader.pages):
            f.write(f"--- PAGE {idx + 1} ---\n")
            text = page.extract_text()
            if text:
                f.write(text)
            else:
                f.write("[No text found on this page]\n")
            f.write("\n\n")
    print(f"Extraction completed. Saved to {txt_path}")

if __name__ == "__main__":
    pdf_file = "Informe Técnico.pdf"
    output_file = "scratch/extracted_text.txt"
    extract_text_from_pdf(pdf_file, output_file)
