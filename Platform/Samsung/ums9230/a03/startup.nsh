@echo -off
echo "========================================"
echo " X6525 UEFI eMMC Check (startup.nsh)"
echo "========================================"
echo ""
echo "[1/2] map -r:"
map -r
echo ""
echo "[2/2] dblk blk0 1 1 (eMMC GPT Header):"
dblk blk0 1 1
echo ""
echo "=== Done! Look for BLK0..BLKn and EFI PART above ==="
