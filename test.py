import numpy as np

# Generate 5 evenly spaced numbers between 0 and 10 (inclusive)
arr1 = np.linspace(0, 10, 5)
print(f"Array 1: {arr1}")

# Generate 5 evenly spaced numbers between 0 and 10 (exclusive of 10)
arr2 = np.linspace(0, 10, 5, endpoint=False)
print(f"Array 2: {arr2}")

# Generate 5 evenly spaced numbers and return the step size
arr3, step = np.linspace(0, 10, 5, retstep=True)
print(f"Array 3: {arr3}, Step size: {step}")