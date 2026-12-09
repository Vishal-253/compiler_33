

# Fuzzy Logic Based Washing Machine

# 1. Universal Membership Function
def membership(x, a, b, c):
    if x == b:
        return 1
    elif x <= a or x >= c:
        return 0
    elif x < b:
        return (x - a) / (b - a)
    else:
        return (c - x) / (c - b)


# 2. Fuzzification
def fuzzify(dirt, clothes):

    low_dirt = membership(dirt, 0, 0, 50)
    medium_dirt = membership(dirt, 0, 50, 100)
    high_dirt = membership(dirt, 50, 100, 100)

    low_clothes = membership(clothes, 0, 0, 5)
    medium_clothes = membership(clothes, 0, 5, 10)
    high_clothes = membership(clothes, 5, 10, 10)

    return (low_dirt, medium_dirt, high_dirt,
            low_clothes, medium_clothes, high_clothes)


# 3. Fuzzy Rules
def apply_rules(f):

    ld, md, hd, lc, mc, hc = f

    short = max(min(ld, lc), min(ld, mc))

    medium = max(min(md, lc), min(md, mc))

    long = max(hd, hc)

    return short, medium, long


# 4. Defuzzification
def defuzzify(short, medium, long):

    total = short + medium + long

    if total == 0:
        return 0

    time = (short * 0 + medium * 30 + long * 60) / total

    return time


# 5. Main Function
def main():

    dirt = float(input("Enter dirt level (0-100): "))
    clothes = float(input("Enter clothes quantity (0-10 kg): "))

    if dirt < 0 or dirt > 100 or clothes < 0 or clothes > 10:
        print("Invalid Input!")
        return

    f = fuzzify(dirt, clothes)

    short, medium, long = apply_rules(f)

    washing_time = defuzzify(short, medium, long)

    print("\nWashing Time:", round(washing_time, 2), "minutes")


main()

# Take graph input
graph = {}

n = int(input("Enter number of edges: "))

print("Enter edges (source destination cost):")

for i in range(n):
    u, v, w = input().split()
    w = int(w)

    if u not in graph:
        graph[u] = []

    if v not in graph:
        graph[v] = []

    graph[u].append((v, w))

# Take start and goal
start = input("Enter start node: ")
goal = input("Enter goal node: ")


# Uniform Cost Search
def ucs(start, goal):
    queue = [(0, start, [start])]
    visited = set()

    while queue:
        queue.sort()
        cost, node, path = queue.pop(0)

        if node == goal:
            return path, cost

        if node not in visited:
            visited.add(node)

            for neighbor, weight in graph[node]:
                if neighbor not in visited:
                    queue.append((cost + weight,
                                  neighbor,
                                  path + [neighbor]))

    return None, None


# Depth Limited Search
def dls(node, goal, depth, path):
    if node == goal:
        return path

    if depth == 0:
        return None

    for neighbor, weight in graph[node]:
        if neighbor not in path:
            result = dls(neighbor, goal, depth - 1,
                         path + [neighbor])

            if result:
                return result

    return None


# Iterative Deepening DFS
def iddfs(start, goal):
    for depth in range(len(graph) + 1):
        result = dls(start, goal, depth, [start])

        if result:
            return result

    return None


# Display UCS result
path, cost = ucs(start, goal)

print("\n--- Uniform Cost Search ---")
if path:
    print("Path:", " -> ".join(path))
    print("Cost:", cost)
else:
    print("No path found")


# Display IDDFS result
path = iddfs(start, goal)

print("\n--- Iterative Deepening DFS ---")
if path:
    print("Path:", " -> ".join(path))
    print("Depth:", len(path) - 1)
else:
    print("No path found")

# Heuristic Search Algorithms
# A*, IDA* and RBFS

# Graph input
graph = {}

n = int(input("Enter number of edges: "))

print("Enter edges (source destination cost):")

for i in range(n):
    u, v, cost = input().split()
    cost = int(cost)

    if u not in graph:
        graph[u] = []

    if v not in graph:
        graph[v] = []

    graph[u].append((v, cost))

# Heuristic input
heuristic = {}

nodes = set(graph.keys())

for u in graph:
    for v, weight in graph[u]:
        nodes.add(v)

print("\nEnter heuristic values for each node:")

for node in sorted(nodes):
    heuristic[node] = int(input("h(" + node + "): "))

start = input("\nEnter start node: ")
goal = input("Enter goal node: ")


# BFS
def bfs(start, goal):

    queue = [[start]]
    visited = set()

    while queue:

        path = queue.pop(0)
        node = path[-1]

        if node == goal:
            return path

        if node not in visited:
            visited.add(node)

            for neighbor, weight in graph[node]:

                if neighbor not in visited:
                    queue.append(path + [neighbor])

    return None

# DFS

def dfs(start, goal):

    stack = [[start]]
    visited = set()

    while stack:

        path = stack.pop()
        node = path[-1]

        if node == goal:
            return path

        if node not in visited:
            visited.add(node)

            for neighbor, weight in reversed(graph[node]):

                if neighbor not in visited:
                    stack.append(path + [neighbor])

    return None

# --------------------------------
# 1. A* SEARCH
# --------------------------------

def astar(start, goal):

    open_list = [(heuristic[start], 0, start, [start])]
    visited = set()

    while open_list:

        open_list.sort()
        f, g, node, path = open_list.pop(0)

        if node == goal:
            return path, g

        if node not in visited:
            visited.add(node)

            for neighbor, cost in graph[node]:

                if neighbor not in visited:
                    new_g = g + cost
                    new_f = new_g + heuristic[neighbor]

                    open_list.append(
                        (new_f, new_g, neighbor, path + [neighbor])
                    )

    return None, float('inf')


# --------------------------------
# 2. IDA* SEARCH
# --------------------------------

def ida_star(start, goal):

    def search(node, g, bound, path):

        f = g + heuristic[node]

        if f > bound:
            return f

        if node == goal:
            return path, g

        minimum = float('inf')

        for neighbor, cost in graph[node].items():

            if neighbor not in path:

                result = search(
                    neighbor,
                    g + cost,
                    bound,
                    path + [neighbor]
                )

                if isinstance(result, tuple):
                    return result

                minimum = min(minimum, result)

        return minimum

    bound = heuristic[start]

    while True:

        result = search(start, 0, bound, [start])

        if isinstance(result, tuple):
            return result

        if result == float('inf'):
            return None, float('inf')

        bound = result


# # --------------------------------
# # 3. RBFS SEARCH
# # --------------------------------

# def rbfs(node, goal, g, f_limit, path):

#     if node == goal:
#         return path, g, g + heuristic[node]

#     successors = []

#     for neighbor, cost in graph[node].items():

#         if neighbor not in path:

#             new_g = g + cost
#             new_f = max(
#                 new_g + heuristic[neighbor],
#                 heuristic[node] + g
#             )

#             successors.append(
#                 [new_f, neighbor, new_g, path + [neighbor]]
#             )

#     if not successors:
#         return None, float('inf'), float('inf')

#     while successors:

#         successors.sort(key=lambda x: x[0])

#         best = successors[0]

#         if best[0] > f_limit:
#             return None, float('inf'), best[0]

#         if len(successors) > 1:
#             alternative = successors[1][0]
#         else:
#             alternative = float('inf')

#         result, cost, new_f = rbfs(
#             best[1],
#             goal,
#             best[2],
#             min(f_limit, alternative),
#             best[3]
#         )

#         if result is not None:
#             return result, cost, new_f

#         successors[0][0] = new_f

#     return None, float('inf'), float('inf')


# def run_rbfs(start, goal):

#     path, cost, f = rbfs(
#         start, goal, 0, float('inf'), [start]
#     )

#     return path, cost


# --------------------------------
# DISPLAY RESULTS
# --------------------------------

print("\n========== RESULTS ==========")

path, cost = astar(start, goal)
print("\nA* Search:")
print("Path:", path)
print("Cost:", cost)

# path, cost = ida_star(start, goal)
# print("\nIDA* Search:")
# print("Path:", path)
# print("Cost:", cost)

# path, cost = run_rbfs(start, goal)
# print("\nRBFS Search:")
# print("Path:", path)
# print("Cost:", cost)

# Vacuum Cleaner Agent for n Rooms

def simple_reflex(percept):
    if percept == "Dirty":
        return "Suck"
    else:
        return "Right"


def model_based(percept, room, state):
    # Update internal state
    state[room] = percept

    if percept == "Dirty":
        return "Suck"

    # Find an uncleaned room
    for i in range(len(state)):
        if state[i] != "Clean":
            return "Move to " + str(i)

    return "Stop"


def goal_based(state):
    # Goal: Clean all rooms
    for i in range(len(state)):
        if state[i] != "Clean":
            return "Move to " + str(i)

    return "Goal Achieved"


def utility_based(state, room):
    # Utility values
    utilities = {
        "Dirty": 10,
        "Clean": 0
    }

    if utilities[state[room]] > 0:
        return "Suck"

    # Move to the nearest dirty room
    for i in range(len(state)):
        if utilities[state[i]] > 0:
            return "Move to " + str(i)

    return "Stop"


# Main Program
n = int(input("Enter number of rooms: "))

rooms = []

for i in range(n):
    status = input("Enter status of room " + str(i) +
                   " (Clean/Dirty): ").capitalize()
    rooms.append(status)

print("\nInitial Room Status:", rooms)

# Choose Agent
print("\n1. Simple Reflex Agent")
print("2. Model Based Agent")
print("3. Goal Based Agent")
print("4. Utility Based Agent")

choice = int(input("Choose agent: "))

position = 0
internal_state = ["Unknown"] * n

print("\n--- Agent Execution ---")

while True:

    if choice == 1:
        percept = rooms[position]
        action = simple_reflex(percept)

    elif choice == 2:
        percept = rooms[position]
        action = model_based(percept, position, internal_state)

    elif choice == 3:
        action = goal_based(rooms)

    elif choice == 4:
        action = utility_based(rooms, position)

    else:
        print("Invalid choice!")
        break

    print("Current Room:", position)
    print("Room Status:", rooms[position])
    print("Action:", action)

    if action == "Suck":
        rooms[position] = "Clean"

    elif action.startswith("Move to"):
        position = int(action.split()[-1])

    elif action == "Right":
        position = (position + 1) % n

    elif action == "Goal Achieved" or action == "Stop":
        print("\nAll rooms cleaned!")
        break

    # Stop when all rooms are clean
    if all(room == "Clean" for room in rooms):
        print(rooms)
        print("\nAll rooms cleaned!")
        break

    print("Updated Rooms:", rooms)
    print("-------------------")

# Wumpus World with Sensors

world = [
    ['S', ' ', 'P', ' '],
    [' ', 'W', ' ', 'P'],
    [' ', ' ', ' ', ' '],
    ['P', ' ', 'G', ' ']
]

x, y = 0, 0
path = [(x, y)]

while True:
    print("\nCurrent Position:", (x, y))

    # Sensors
    breeze = False
    stench = False
    glitter = False

    for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
        nx = x + dx
        ny = y + dy

        if 0 <= nx < 4 and 0 <= ny < 4:
            if world[nx][ny] == 'P':
                breeze = True
            if world[nx][ny] == 'W':
                stench = True

    if world[x][y] == 'G':
        glitter = True

    # Display percepts
    print("\nSensors:")
    print("Breeze:", breeze)
    print("Stench:", stench)
    print("Glitter:", glitter)

    if glitter:
        print("Gold found! Agent wins!")
        break

    print("\n1. Up")
    print("2. Down")
    print("3. Left")
    print("4. Right")

    choice = int(input("Enter your move: "))

    if choice == 1:
        nx, ny = x - 1, y
    elif choice == 2:
        nx, ny = x + 1, y
    elif choice == 3:
        nx, ny = x, y - 1
    elif choice == 4:
        nx, ny = x, y + 1
    else:
        print("Invalid choice!")
        continue

    # Check boundaries
    if nx < 0 or nx >= 4 or ny < 0 or ny >= 4:
        print("Outside world! Try again.")
        continue

    x, y = nx, ny
    path.append((x, y))

    if world[x][y] == 'W':
        print("Agent eaten by Wumpus!")
        break

    elif world[x][y] == 'P':
        print("Agent fell into a pit!")
        break

# Display path
print("\nAgent Path:")
print(" -> ".join(str(pos) for pos in path))

# Final result
if world[x][y] == 'G':
    print("SUCCESS: Gold found!")
else:
    print("FAILURE: Agent died!")

## hill clombing n queens
import random

# Calculate number of attacking pairs
def heuristic(board):
    n = len(board)
    conflicts = 0

    for i in range(n):
        for j in range(i + 1, n):
            if board[i] == board[j]:
                conflicts += 1

            if abs(board[i] - board[j]) == abs(i - j):
                conflicts += 1

    return conflicts


# Generate a random board
def random_board(n):
    return [random.randint(0, n - 1) for i in range(n)]


# Generate all neighboring states
def get_neighbors(board):
    n = len(board)
    neighbors = []

    for col in range(n):
        for row in range(n):
            if row != board[col]:
                new_board = board.copy()
                new_board[col] = row
                neighbors.append(new_board)

    return neighbors


# Display chessboard
def display(board):
    n = len(board)

    for row in range(n):
        for col in range(n):
            if board[col] == row:
                print("Q", end=" ")
            else:
                print(".", end=" ")
        print()

    print("Heuristic:", heuristic(board))


# 1. Simple Hill Climbing
def hill_climbing(n):
    board = random_board(n)

    while True:
        current_h = heuristic(board)

        if current_h == 0:
            return board

        neighbors = get_neighbors(board)
        random.shuffle(neighbors)

        for neighbor in neighbors:
            if heuristic(neighbor) < current_h:
                board = neighbor
                break
        else:
            return board


# 2. Stochastic Hill Climbing
def stochastic_hill_climbing(n):
    board = random_board(n)

    while True:
        current_h = heuristic(board)

        if current_h == 0:
            return board

        neighbors = get_neighbors(board)

        better = [x for x in neighbors
                  if heuristic(x) < current_h]

        if not better:
            return board

        board = random.choice(better)


# 3. Random Walk
def random_walk(n):
    board = random_board(n)

    while True:
        if heuristic(board) == 0:
            return board

        neighbors = get_neighbors(board)
        board = random.choice(neighbors)


# 4. Random Restart Hill Climbing
def random_restart(n):
    while True:
        board = hill_climbing(n)

        if heuristic(board) == 0:
            return board


# Main program
n = int(input("Enter number of queens: "))

print("\n1. Simple Hill Climbing")
print("2. Stochastic Hill Climbing")
print("3. Random Walk")
print("4. Random Restart Hill Climbing")

choice = int(input("Enter your choice: "))

if choice == 1:
    solution = hill_climbing(n)

elif choice == 2:
    solution = stochastic_hill_climbing(n)

elif choice == 3:
    solution = random_walk(n)

elif choice == 4:
    solution = random_restart(n)

else:
    print("Invalid choice")
    exit()

print("\nFinal Board:")
display(solution)

if heuristic(solution) == 0:
    print("Solution Found!")
else:
    print("Local Minimum Reached!")

# LOCAL BEAM * PUZZLE
# Goal state
goal = [
    [1, 2, 3],
    [4, 5, 6],
    [7, 8, 0]
]

# Convert board into tuple
def convert(board):
    return tuple(tuple(row) for row in board)


# Manhattan Distance
def heuristic(board):
    distance = 0

    for i in range(3):
        for j in range(3):
            value = board[i][j]

            if value != 0:
                goal_x = (value - 1) // 3
                goal_y = (value - 1) % 3

                distance += abs(i - goal_x) + abs(j - goal_y)

    return distance

# Misplaced Tiles Heuristic
# def heuristic(board):
#     misplaced = 0

#     for i in range(3):
#         for j in range(3):
#             if board[i][j] != 0 and board[i][j] != goal[i][j]:
#                 misplaced += 1

#     return misplaced

# Find neighboring states
def get_neighbors(board):
    neighbors = []

    # Find blank position
    for i in range(3):
        for j in range(3):
            if board[i][j] == 0:
                x, y = i, j

    # Possible movements
    moves = [(0, 1), (0, -1), (1, 0), (-1, 0)]

    for dx, dy in moves:
        nx = x + dx
        ny = y + dy

        if 0 <= nx < 3 and 0 <= ny < 3:
            new_board = [row[:] for row in board]

            new_board[x][y], new_board[nx][ny] = \
                new_board[nx][ny], new_board[x][y]

            neighbors.append(new_board)

    return neighbors


# Display board
def display(board):
    for row in board:
        print(*row)
    print()


# Local Beam Search
def local_beam_search(initial, k):

    beam = [(initial, [initial])]
    visited = {convert(initial)}
    iterations = 0

    while beam:

        iterations += 1

        # Check goal
        for board, path in beam:
            if board == goal:
                return path, iterations

        candidates = []

        # Generate neighbors of all beam states
        for board, path in beam:
            for neighbor in get_neighbors(board):

                state = convert(neighbor)

                if state not in visited:
                    visited.add(state)
                    candidates.append((neighbor, path + [neighbor]))

        # No more states
        if not candidates:
            break

        # Select k best states
        candidates.sort(key=lambda x: heuristic(x[0]))
        beam = candidates[:k]

    return None, iterations


# Main program
initial = []

print("Enter initial state (use 0 for blank):")

for i in range(3):
    row = list(map(int, input().split()))
    initial.append(row)

k = int(input("Enter beam width (k): "))

print("\nInitial State:")
display(initial)

print("Goal State:")
display(goal)

path, iterations = local_beam_search(initial, k)

print("Number of iterations:", iterations)

if path:
    print("\nSolution Found!")
    print("Path length:", len(path) - 1)

    for i, state in enumerate(path):
        print("Step", i)
        display(state)

else:
    print("Failure! Goal state not found.")

# N queens Genetic
import random

# Generate random chromosome
def create_board(n):
    return [random.randint(0, n-1) for i in range(n)]


# Calculate fitness
def fitness(board):
    n = len(board)
    conflicts = 0

    for i in range(n):
        for j in range(i+1, n):

            if board[i] == board[j]:
                conflicts += 1

            if abs(board[i] - board[j]) == abs(i-j):
                conflicts += 1

    total = n * (n-1) // 2

    return total - conflicts


# Selection: Select the best chromosome
def selection(population):
    population.sort(key=fitness, reverse=True)
    return population[:2]


# Single point crossover
def crossover(parent1, parent2):
    point = random.randint(1, len(parent1)-1)

    child = parent1[:point] + parent2[point:]

    return child


# Mutation: Change a random queen's row
def mutation(board):
    n = len(board)

    col = random.randint(0, n-1)
    row = random.randint(0, n-1)

    board[col] = row

    return board


# Display chessboard
def display(board):
    n = len(board)

    for row in range(n):
        for col in range(n):
            if board[col] == row:
                print("Q", end=" ")
            else:
                print(".", end=" ")
        print()


# Genetic Algorithm
def genetic_algorithm(n):

    population_size = 100
    max_iterations = 1000

    population = [create_board(n)
                  for i in range(population_size)]

    total = n * (n-1) // 2

    for iteration in range(1, max_iterations+1):

        # Check for solution
        for board in population:
            if fitness(board) == total:
                return board, iteration

        # Selection
        parents = selection(population)

        new_population = parents.copy()

        # Generate new population
        while len(new_population) < population_size:

            child = crossover(parents[0], parents[1])

            if random.random() < 0.2:
                child = mutation(child)

            new_population.append(child)

        population = new_population

    return None, max_iterations


# Main program
n = int(input("Enter number of queens: "))

print("\nInitial State:")
initial = create_board(n)
display(initial)

solution, iterations = genetic_algorithm(n)

print("\nNumber of Iterations:", iterations)

if solution:
    print("\nGoal State:")
    display(solution)

    print("Solution Found!")

else:
    print("Failure! Solution not found.")

# Tic tac toe minimax
# Initialize board
board = [" " for i in range(9)]

# Display board
def display():
    for i in range(0, 9, 3):
        print("|".join(board[i:i+3]))
        if i < 6:
            print("-----")


# Check winner
def winner(player):
    win = [
        [0,1,2], [3,4,5], [6,7,8],
        [0,3,6], [1,4,7], [2,5,8],
        [0,4,8], [2,4,6]
    ]

    for line in win:
        if all(board[i] == player for i in line):
            return True

    return False


# Minimax algorithm
def minimax(is_max):

    if winner("O"):
        return 1

    if winner("X"):
        return -1

    if " " not in board:
        return 0

    if is_max:
        best = -100

        for i in range(9):
            if board[i] == " ":
                board[i] = "O"
                score = minimax(False)
                board[i] = " "
                best = max(best, score)

        return best

    else:
        best = 100

        for i in range(9):
            if board[i] == " ":
                board[i] = "X"
                score = minimax(True)
                board[i] = " "
                best = min(best, score)

        return best


# Computer's move
def computer_move():

    best_score = -100
    move = -1

    for i in range(9):
        if board[i] == " ":
            board[i] = "O"
            score = minimax(False)
            board[i] = " "

            if score > best_score:
                best_score = score
                move = i

    if move != -1:
        board[move] = "O"


# Main program
print("TIC TAC TOE")
print("You are X, Computer is O")

while True:

    display()

    # Human move
    pos = int(input("Enter position (1-9): ")) - 1

    if pos < 0 or pos > 8 or board[pos] != " ":
        print("Invalid move! Try again.")
        continue

    board[pos] = "X"

    if winner("X"):
        display()
        print("You win!")
        break

    if " " not in board:
        display()
        print("Draw!")
        break

    # Computer move
    computer_move()

    if winner("O"):
        display()
        print("Computer wins!")
        break

    if " " not in board:
        display()
        print("Draw!")
        break

# 8 puzzle minimax
# Goal state
goal = [
    [1, 2, 3],
    [4, 5, 6],
    [7, 8, 0]
]


# Display board
def display(board):
    for row in board:
        print(*row)
    print()


# Manhattan distance
def heuristic(board):
    distance = 0

    for i in range(3):
        for j in range(3):
            value = board[i][j]

            if value != 0:
                x = (value - 1) // 3
                y = (value - 1) % 3

                distance += abs(i - x) + abs(j - y)

    return distance


# Generate neighboring states
def get_neighbors(board):
    neighbors = []

    for i in range(3):
        for j in range(3):
            if board[i][j] == 0:
                x, y = i, j

    moves = [(0,1), (0,-1), (1,0), (-1,0)]

    for dx, dy in moves:
        nx = x + dx
        ny = y + dy

        if 0 <= nx < 3 and 0 <= ny < 3:
            new_board = [row[:] for row in board]

            new_board[x][y], new_board[nx][ny] = \
                new_board[nx][ny], new_board[x][y]

            neighbors.append(new_board)

    return neighbors


# Minimax algorithm
def minimax(board, depth, is_max, visited):

    if board == goal:
        return 100 - depth, []

    if depth == 0:
        return -heuristic(board), []

    best_score = -999 if is_max else 999
    best_path = []

    for neighbor in get_neighbors(board):

        state = tuple(map(tuple, neighbor))

        if state in visited:
            continue

        visited.add(state)

        score, path = minimax(
            neighbor, depth - 1, not is_max, visited
        )

        visited.remove(state)

        if is_max:
            if score > best_score:
                best_score = score
                best_path = [neighbor] + path

        else:
            if score < best_score:
                best_score = score
                best_path = [neighbor] + path

    return best_score, best_path


# Main program
initial = []

print("Enter initial state:")

for i in range(3):
    initial.append(list(map(int, input().split())))

depth = int(input("Enter search depth: "))

print("\nInitial State:")
display(initial)

print("Goal State:")
display(goal)

score, path = minimax(initial, depth, True, {tuple(map(tuple, initial))})

if score > -999 and path:
    print("Solution Path:")

    for i, state in enumerate(path):
        print("Step", i + 1)
        display(state)

    if path[-1] == goal:
        print("Goal Reached!")
    else:
        print("Depth limit reached. Optimal solution not guaranteed.")

elif initial == goal:
    print("Initial state is already the goal!")

else:
    print("No solution found within the given search depth.")

# Initialize board
board = [" " for i in range(9)]


# Display board
def display():
    for i in range(0, 9, 3):
        print("|".join(board[i:i+3]))
        if i < 6:
            print("-----")


# Check winner
def winner(player):
    win = [
        [0,1,2], [3,4,5], [6,7,8],
        [0,3,6], [1,4,7], [2,5,8],
        [0,4,8], [2,4,6]
    ]

    for line in win:
        if all(board[i] == player for i in line):
            return True

    return False


# Minimax with Alpha-Beta Pruning
def minimax(is_max, alpha, beta):

    if winner("O"):
        return 1

    if winner("X"):
        return -1

    if " " not in board:
        return 0

    if is_max:
        best = -100

        for i in range(9):
            if board[i] == " ":
                board[i] = "O"

                score = minimax(False, alpha, beta)

                board[i] = " "

                best = max(best, score)
                alpha = max(alpha, best)

                if beta <= alpha:
                    break

        return best

    else:
        best = 100

        for i in range(9):
            if board[i] == " ":
                board[i] = "X"

                score = minimax(True, alpha, beta)

                board[i] = " "

                best = min(best, score)
                beta = min(beta, best)

                if beta <= alpha:
                    break

        return best


# Computer move
def computer_move():

    best_score = -100
    move = -1

    for i in range(9):
        if board[i] == " ":

            board[i] = "O"

            score = minimax(False, -100, 100)

            board[i] = " "

            if score > best_score:
                best_score = score
                move = i

    if move != -1:
        board[move] = "O"


# Main program
print("TIC TAC TOE")
print("Human = X")
print("Computer = O")

while True:

    display()

    # Human move
    pos = int(input("Enter position (1-9): ")) - 1

    if pos < 0 or pos > 8 or board[pos] != " ":
        print("Invalid move! Try again.")
        continue

    board[pos] = "X"

    if winner("X"):
        display()
        print("You Win!")
        break

    if " " not in board:
        display()
        print("Draw!")
        break

    # Computer move
    computer_move()

    print("\nComputer's Move:")
    display()

    if winner("O"):
        print("You Lose! Computer Wins!")
        break

    if " " not in board:
        print("Draw!")
        break
