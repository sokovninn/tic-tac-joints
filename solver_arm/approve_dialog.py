"""Window that shows a drawing preview and asks the person at the robot to approve it.

    python approve_dialog.py preview.png "title"

Exit code 0 = approved, 1 = rejected or closed. Run by draw_server.py; the answer comes from a mouse click
on this machine's screen, so the model that asked for the drawing cannot give it.
"""

import sys
import tkinter as tk

from PIL import Image, ImageTk


def main():
    path, title = sys.argv[1], sys.argv[2]
    root = tk.Tk()
    root.title("Robot drawing: approve?")
    root.attributes("-topmost", True)
    answer = {"ok": False}
    tk.Label(root, text=title, font=("Sans", 13), wraplength=520, justify="left").pack(padx=12, pady=(12, 6))
    img = ImageTk.PhotoImage(Image.open(path).resize((500, 500)))
    tk.Label(root, image=img, borderwidth=1, relief="solid").pack(padx=12)
    tk.Label(root, text="Paper in place, marker cap off, nothing in the arm's way?", font=("Sans", 11)).pack(pady=6)
    row = tk.Frame(root)
    row.pack(pady=(0, 12))

    def done(ok):
        answer["ok"] = ok
        root.destroy()

    tk.Button(row, text="Draw it", width=14, command=lambda: done(True)).pack(side="left", padx=8)
    tk.Button(row, text="Reject", width=14, command=lambda: done(False)).pack(side="left", padx=8)
    root.after(120_000, lambda: done(False))  # nobody answered in two minutes: treat as rejected
    root.mainloop()
    sys.exit(0 if answer["ok"] else 1)


if __name__ == "__main__":
    main()
