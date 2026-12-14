"""Compatibility entry point for the SafeDrive-RT Tesla demo."""
import runpy

if __name__ == "__main__":
    runpy.run_module("carla_tesla", run_name="__main__")
