import pandas as pd
import numpy as np

def check_csv_structure(file_path):
    print(f"=== STRUCTURE OF {file_path} ===")
    df = pd.read_csv(file_path, header=None)
    print("Shape:", df.shape)
    print("First 5 rows:")
    print(df.head())
    print("Unique values in column 0 (PWM):", df[0].unique())

if __name__ == "__main__":
    check_csv_structure("datos_friccion_eslabon1.csv")
    check_csv_structure("datos_friccion_eslabon2.csv")
