import re
import matplotlib.pyplot as plt
from pathlib import Path
from mpl_toolkits.axes_grid1.inset_locator import inset_axes
import numpy as np
from scipy.optimize import curve_fit

# Function to parse the log file
def parse_log_file(file_path):
    aghf_data = {"bodies": [], "mean_duration": [], "std_dev": []}
    jacobian_data = {"bodies": [], "mean_duration": [], "std_dev": []}

    with open(file_path, 'r') as file:
        log_data = file.read()

    sections = log_data.split("################################")

    for section in sections:
        if "AGHF RHS computation" in section or "Jacobian computation" in section:
            # Extract relevant information
            num_bodies = int(re.search(r"Number of Bodies: (\d+)", section).group(1))
            mean_duration = float(re.search(r"Mean duration: ([\d.e+-]+) us", section).group(1))
            std_dev = float(re.search(r"Standard deviation: ([\d.e+-]+) us", section).group(1))

            # Store data accordingly
            if "AGHF RHS computation" in section:
                aghf_data["bodies"].append(num_bodies)
                aghf_data["mean_duration"].append(mean_duration)
                aghf_data["std_dev"].append(std_dev)
            elif "Jacobian computation" in section:
                jacobian_data["bodies"].append(num_bodies)
                jacobian_data["mean_duration"].append(mean_duration)
                jacobian_data["std_dev"].append(std_dev)

    return aghf_data, jacobian_data

def get_plot_polynomial_format(coefficients):
    # Create a formatted label for the polynomial equation
    terms = []
    for power, coef in enumerate(reversed(coefficients)):
        if coef != 0:
            if power == 0:
                terms.append(f"{coef:.2f}")
            elif power == 1:
                terms.append(f"{coef:.2f}N")
            else:
                terms.append(f"{coef:.2f}N^{power}")
                
    # Join the terms in reverse order to match the polynomial format
    polynomial_equation = "$" + " + ".join(terms) + "$"
    # print(polynomial_equation)
    
    return polynomial_equation

# Plot the data
def plot_data(data, title):
    plt.errorbar(data["bodies"], data["mean_duration"], yerr=data["std_dev"], fmt='o', capsize=6, markersize=3, color="#1C7709")  # 'o' for points only, no line
    
    #Calculte quadratic fit
    # Define a quadratic function with only the x^2 term
    # def quadratic_only(x, a):
    #     return a * x**3

    # # Fit the model to the data
    # popt, _ = curve_fit(quadratic_only, data["bodies"], data["mean_duration"])

    # # Get the coefficient for x^2
    # a = popt[0]

    # # Generate x values and evaluate the biased polynomial
    # x = np.linspace(min(data["bodies"]), max(data["bodies"]), 100)
    # y = quadratic_only(x, a)
    # plt.plot(x, y, linestyle='--', color='r', label=f'Best fit: y = {a:.2f}x^3')
    
    # Calculate and plot the line of best fit
    coefficients = np.polyfit(data["bodies"], data["mean_duration"], 3)
    polynomial = np.poly1d(coefficients)
    x = np.linspace(min(data["bodies"]), max(data["bodies"]), 100)
    poly_label_format = get_plot_polynomial_format(coefficients=coefficients)
    
    # plot line of best fit no label
    # plt.plot(x, polynomial(x), linewidth=0.5, linestyle='--', color="#1C7709")
    
    # plot line of best fit with label
    plt.plot(x, polynomial(x), linewidth=0.5, linestyle='--', color="#1C7709", 
         label=f'Best fit: {poly_label_format}')
    plt.legend(bbox_to_anchor=(0.0, 1.1), loc='upper left')

    plt.xlabel("N")
    plt.ylabel(title)
    # plt.title(title)
    plt.xticks(data["bodies"])  # Set x-axis to only show integer ticks
    plt.grid(True)
    
    # plt.legend(loc = "best")
    # plt.legend(bbox_to_anchor=(0.0, 1.1), loc='upper left')
    
    # Save the plot as a PDF
    plt.tight_layout()
    # plt.show()
    plt.savefig(title, format='pdf')
    plt.close()
    
# Plot the data
def plot_jacobian_data(data, title):
    # Create the main plot
    fig, ax = plt.subplots()
    ax.errorbar(data["bodies"], data["mean_duration"], yerr=data["std_dev"], fmt='o', capsize=5, markersize=3, color="#1C7709")


    # Calculate and plot the line of best fit
    coefficients = np.polyfit(data["bodies"], data["mean_duration"], 4)
    polynomial = np.poly1d(coefficients)
    x = np.linspace(min(data["bodies"]), max(data["bodies"]), 100)
    poly_label_format = get_plot_polynomial_format(coefficients=coefficients)
    
    # plot line of best fit no label
    # plt.plot(x, polynomial(x), linewidth=0.5, linestyle='--', color="#1C7709")
    
    # plot line of best fit with label
    plt.plot(x, polynomial(x), linewidth=0.5, linestyle='--', color="#1C7709", 
         label=f'Best fit: {poly_label_format}')
    ax.legend(bbox_to_anchor=(0.0, 1.1), loc='upper left')
    
    
    ax.set_xticks(data["bodies"])
    ax.set_title("")
    ax.grid(True)
    # ax.legend(loc = "best")
    # ax.legend(bbox_to_anchor=(0.0, 1.1), loc='upper left')
    
    # Define the area to zoom into (e.g., x between 2 and 3)
    # Create an inset plot
    axins = ax.inset_axes([0.36, 0.58, 0.4, 0.4], xlim=(1, 8), ylim=(0, 350))

    # Plot the zoomed-in section
    axins.errorbar(data["bodies"], data["mean_duration"], yerr=data["std_dev"], fmt='o', capsize=5, markersize=3, color="#1C7709")  # Larger markers in inset
    
    # plot line of best fit no label
    # axins.plot(x, polynomial(x), linewidth=0.5, linestyle='--', color="#1C7709")
    
    # plot line of best fit with label
    axins.plot(x, polynomial(x), linewidth=0.5, linestyle='--', color="#1C7709", 
         label=f'Best fit: {np.poly1d(coefficients)}')
    
    # Add grid and labels for the inset plot
    xticks_inside = [1] + data["bodies"][0:-1]
    axins.grid(True)
    axins.set_xticks(xticks_inside)  # Custom ticks for better visualization
    axins.set_yticks([0, 50, 100, 150, 200, 250, 300])  # Custom ticks for better visualization

    # Highlight the zoomed area on the main plot with a rectangle
    ax.indicate_inset_zoom(axins)
    
    # # Save the plot as a PDF
    # plt.tight_layout()
    plt.xlabel("N")
    plt.ylabel(title)
    plt.savefig(title, format='pdf')
    plt.close()

def main():
    # Specify the log file path
    log_file_path = Path("AGHF_RHS_benchmarking.log")

    # Parse the log file
    aghf_data, jacobian_data = parse_log_file(log_file_path)

    # Plot for AGHF RHS computation without connecting lines
    plot_data(aghf_data, "AGHF Evaluation time $(\mu s)$")

    # Plot for Jacobian computation without connecting lines
    plot_jacobian_data(jacobian_data, "AGHF Jacobian Evaluation time $(\mu s)$")
    

if __name__ == "__main__":
    main()