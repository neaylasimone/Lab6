// schedsim.c
// C program for CPU Scheduling Simulation
#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include "process.h"
#include "util.h"

// Helper to reset wt/tat (useful in case parse_file leaves old values)
static void resetProcessTimes(ProcessType plist[], int n) {
    for (int i = 0; i < n; i++) {
        plist[i].wt = 0;
        plist[i].tat = 0;
    }
}

// ===================== FCFS =====================
// Function to find waiting time for FCFS (handles arrival gaps correctly)
void findWaitingTime(ProcessType plist[], int n) {
    int time = 0;

    for (int i = 0; i < n; i++) {
        if (time < plist[i].art)
            time = plist[i].art;

        plist[i].wt = time - plist[i].art;
        if (plist[i].wt < 0) plist[i].wt = 0;

        time += plist[i].bt;
    }
}

// Function to calculate turn around time
void findTurnAroundTime(ProcessType plist[], int n) {
    for (int i = 0; i < n; i++)
        plist[i].tat = plist[i].bt + plist[i].wt;
}

// Wrapper for FCFS average time calculation
void findavgTimeFCFS(ProcessType plist[], int n) {
    resetProcessTimes(plist, n);
    findWaitingTime(plist, n);
    findTurnAroundTime(plist, n);
    printf("\n*********\nFCFS\n");
}

// ===================== SRTF (Preemptive SJF) =====================
void findWaitingTimeSJF(ProcessType plist[], int n) {
    /*
     * Preemptive SJF / SRTF
     * 1. Traverse until all processes are done
     * 2. At each time unit, pick process with min remaining time among arrived processes
     * 3. Reduce remaining time
     * 4. When remaining = 0, compute waiting time
     */
    int *remaining = (int *) malloc(sizeof(int) * n);
    if (!remaining) {
        fprintf(stderr, "Memory allocation failed\n");
        exit(1);
    }

    for (int i = 0; i < n; i++)
        remaining[i] = plist[i].bt;

    int completed = 0, t = 0;

    while (completed < n) {
        int min_bt = INT_MAX;
        int min_index = -1;

        for (int i = 0; i < n; i++) {
            if (plist[i].art <= t && remaining[i] > 0 && remaining[i] < min_bt) {
                min_bt = remaining[i];
                min_index = i;
            }
        }

        if (min_index == -1) {
            t++; // idle time
            continue;
        }

        remaining[min_index]--;
        t++;

        if (remaining[min_index] == 0) {
            plist[min_index].wt = t - plist[min_index].bt - plist[min_index].art;
            if (plist[min_index].wt < 0) plist[min_index].wt = 0;
            completed++;
        }
    }

    free(remaining);
}

void findavgTimeSJF(ProcessType plist[], int n) {
    resetProcessTimes(plist, n);
    findWaitingTimeSJF(plist, n);
    findTurnAroundTime(plist, n);
    printf("\n*********\nSRTF (Preemptive SJF)\n");
}

// ===================== Priority Scheduling =====================
void findWaitingTimePriority(ProcessType plist[], int n) {
    /*
     * Preemptive Priority Scheduling respecting arrival times
     * At each time unit, select the process with highest priority (largest number)
     * among arrived and unfinished processes.
     */
    int *remaining = (int *) malloc(sizeof(int) * n);
    if (!remaining) {
        fprintf(stderr, "Memory allocation failed\n");
        exit(1);
    }

    for (int i = 0; i < n; i++)
        remaining[i] = plist[i].bt;

    int completed = 0, t = 0;

    while (completed < n) {
        int highest_pri = INT_MIN;
        int idx = -1;

        // Find process with highest priority that has arrived
        for (int i = 0; i < n; i++) {
            if (plist[i].art <= t && remaining[i] > 0) {
                if (plist[i].pri > highest_pri) {
                    highest_pri = plist[i].pri;
                    idx = i;
                }
            }
        }

        // No available process? CPU idle
        if (idx == -1) {
            t++;
            continue;
        }

        // Execute 1 time unit
        remaining[idx]--;
        t++;

        // Process finished
        if (remaining[idx] == 0) {
            plist[idx].wt = t - plist[idx].bt - plist[idx].art;
            if (plist[idx].wt < 0) plist[idx].wt = 0;
            completed++;
        }
    }

    free(remaining);
}

void findavgTimePriority(ProcessType plist[], int n) {
    resetProcessTimes(plist, n);
    findWaitingTimePriority(plist, n);
    findTurnAroundTime(plist, n);
    printf("\n*********\nPriority Scheduling\n");
}

// ===================== Round Robin =====================
void findWaitingTimeRR(ProcessType plist[], int n, int quantum) {
    /*
     * Round Robin scheduling respecting arrival times
     * Traverse processes cyclically and only schedule those which have arrived
     */
    int *remaining = (int *) malloc(sizeof(int) * n);
    if (!remaining) {
        fprintf(stderr, "Memory allocation failed\n");
        exit(1);
    }

    for (int i = 0; i < n; i++)
        remaining[i] = plist[i].bt;

    int t = 0;
    int finishedCount = 0;

    // To avoid infinite loop, loop until all finished.
    while (finishedCount < n) {
        int progressed = 0; // detect if any scheduling happened this cycle

        for (int i = 0; i < n; i++) {
            if (plist[i].art <= t && remaining[i] > 0) {
                progressed = 1;
                if (remaining[i] > quantum) {
                    remaining[i] -= quantum;
                    t += quantum;
                } else {
                    t += remaining[i];
                    plist[i].wt = t - plist[i].bt - plist[i].art;
                    if (plist[i].wt < 0) plist[i].wt = 0;
                    remaining[i] = 0;
                    finishedCount++;
                }
            }
        }

        if (!progressed) {
            // Idle time: advance time to earliest next arrival to speed up simulation
            int nextArrival = INT_MAX;
            for (int i = 0; i < n; i++) {
                if (remaining[i] > 0 && plist[i].art > t && plist[i].art < nextArrival)
                    nextArrival = plist[i].art;
            }
            if (nextArrival == INT_MAX) {
                // No future arrivals with remaining > 0; but some jobs may be pending (shouldn't happen)
                t++;
            } else {
                t = nextArrival;
            }
        }
    }

    free(remaining);
}

void findavgTimeRR(ProcessType plist[], int n, int quantum) {
    resetProcessTimes(plist, n);
    findWaitingTimeRR(plist, n, quantum);
    findTurnAroundTime(plist, n);
    printf("\n*********\nRR Quantum = %d\n", quantum);
}

// ===================== Print Metrics =====================
void printMetrics(ProcessType plist[], int n) {
    int total_wt = 0, total_tat = 0;
    float awt, att;

    // Sort by PID for readable output (stable simple sort)
    for (int i = 0; i < n-1; i++) {
        for (int j = i+1; j < n; j++) {
            if (plist[i].pid > plist[j].pid) {
                ProcessType tmp = plist[i];
                plist[i] = plist[j];
                plist[j] = tmp;
            }
        }
    }

    printf("\n\tProcesses\tBurst time\tWaiting time\tTurn around time\n");
    for (int i = 0; i < n; i++) {
        total_wt += plist[i].wt;
        total_tat += plist[i].tat;
        printf("\t%d\t\t%d\t\t%d\t\t%d\n", plist[i].pid, plist[i].bt, plist[i].wt, plist[i].tat);
    }

    awt = (float)total_wt / n;
    att = (float)total_tat / n;

    printf("\nAverage waiting time = %.2f", awt);
    printf("\nAverage turn around time = %.2f\n", att);
}

// ===================== Initialize Processes =====================
ProcessType *initProc(char *filename, int *n) {
    FILE *input_file = fopen(filename, "r");
    if (!input_file) {
        fprintf(stderr, "Error: Invalid filepath\n");
        exit(0);
    }

    ProcessType *plist = parse_file(input_file, n);
    fclose(input_file);
    return plist;
}

// ===================== Main =====================
int main(int argc, char *argv[]) {
    if (argc < 2) {
        fprintf(stderr, "Usage: ./schedsim <input-file-path> [quantum]\n");
        return 1;
    }

    int n, quantum = 2;
    if (argc >= 3) quantum = atoi(argv[2]); // optional quantum argument
    ProcessType *proc_list;

    // FCFS
    n = 0;
    proc_list = initProc(argv[1], &n);
    findavgTimeFCFS(proc_list, n);
    printMetrics(proc_list, n);
    free(proc_list);

    // SRTF (Preemptive SJF)
    n = 0;
    proc_list = initProc(argv[1], &n);
    findavgTimeSJF(proc_list, n);
    printMetrics(proc_list, n);
    free(proc_list);

    // Priority Scheduling
    n = 0;
    proc_list = initProc(argv[1], &n);
    findavgTimePriority(proc_list, n);
    printMetrics(proc_list, n);
    free(proc_list);

    // Round Robin
    n = 0;
    proc_list = initProc(argv[1], &n);
    findavgTimeRR(proc_list, n, quantum);
    printMetrics(proc_list, n);
    free(proc_list);

    return 0;
}
