# File to hold running code on the Raspberry Pi gateway
import paho.mqtt.client as mqtt
import matplotlib
matplotlib.use('TkAgg') 
import matplotlib.pyplot as plt

# 1. Prepare some data
x = [1, 2, 3, 4, 5]
y = [1, 4, 9, 16, 25]

# 2. Create the plot
plt.figure(figsize=(8, 5))
plt.plot(x, y, marker='o', linestyle='-', color='b', label='Growth')

# 3. Add labels and title
plt.title("My First Raspberry Pi Plot")
plt.xlabel("Time (s)")
plt.ylabel("Value")
plt.legend()
plt.grid(True)

# 4. Show the UI window
# When you run this, a window will pop up in your Pi Connect session.
plt.show()


