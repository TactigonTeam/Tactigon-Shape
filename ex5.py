list = [5, 2, 5, 8, 2]
unique_list = []

for i in list:
    if i not in unique_list:
        unique_list.append(i)

print(unique_list);