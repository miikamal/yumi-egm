"""
Yumi EGM Control Library

Python library for controlling ABB YuMi (IRB 14000) robot using Externally Guided Motion (EGM).

Based on ABB_EGM_Python by Roman Parak (https://github.com/rparak/ABB_EGM_Python)
Original work © 2023 Roman Parak, MIT License

Modifications by Miika Malin © 2025-2026
"""

from .egm_core import EGMController

__version__ = "1.0.0"
__all__ = ["EGMController"]
