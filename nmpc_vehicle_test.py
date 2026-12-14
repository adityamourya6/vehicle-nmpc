from acados_template import AcadosOcp, AcadosOcpSolver
import numpy as np

# Create minimal OCP object
ocp = AcadosOcp()
ocp.model_name = 'test_model'

print("ACADOS Python interface works!")
