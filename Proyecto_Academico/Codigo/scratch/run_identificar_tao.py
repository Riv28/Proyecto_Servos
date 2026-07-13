import numpy as np

def run_identification(file_path):
    print(f"=== RUNNING IDENTIFICATION ON {file_path} ===")
    
    # Read the data
    t_list = []
    w_list = []
    with open(file_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) == 2:
                try:
                    t_val = float(parts[0])
                    w_val = float(parts[1])
                    t_list.append(t_val)
                    w_list.append(w_val)
                except ValueError:
                    pass
                    
    t = np.array(t_list) / 1000.0  # ms to seconds
    w = np.array(w_list)
    
    # 1. regime permanent
    w_ss = np.mean(w[-20:])
    print(f"w_ss = {w_ss:.6f} rad/s")
    
    # 2. Filter zone
    idx_trans = (w > 0.05 * w_ss) & (w < 0.90 * w_ss)
    t_fit = t[idx_trans]
    w_fit = w[idx_trans]
    
    y = np.log(1.0 - w_fit / w_ss)
    
    # polyfit y = m*t + c
    m, c = np.polyfit(t_fit, y, 1)
    
    tau_exp = -1.0 / m
    print(f"m = {m:.6f}, c = {c:.6f}")
    print(f"tau = {tau_exp:.6f} seconds ({tau_exp * 1000.0:.2f} ms)")

if __name__ == "__main__":
    run_identification("experimento_tao.txt")
