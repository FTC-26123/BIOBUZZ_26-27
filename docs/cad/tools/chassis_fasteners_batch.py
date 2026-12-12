"""One batch of 10_Chassis fasteners (step 2 rebuild). Load fusion_helpers, web, pod_plate, fasteners first.
batch(app, design, k, n=20): places items k*n .. (k+1)*n of chassis_list + deck_list + splice_list that are missing."""


def all_items(design):
    return chassis_list(design) + deck_list(design) + splice_list(design)


def batch(app, design, k, n=20):
    items = all_items(design)
    return len(items), place_batch(app, design, items[k * n:(k + 1) * n])
