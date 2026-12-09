from pathlib import Path
import nbformat
from nbclient import NotebookClient
path = Path(__file__).with_name('slam_analysis.ipynb')
notebook = nbformat.read(path, as_version=4)
NotebookClient(notebook, timeout=600, resources={'metadata': {'path': str(path.parent)}}).execute()
nbformat.write(notebook, path)
