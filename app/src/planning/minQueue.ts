// Binary min-heap keyed by priority, used as the Theta* open list.
export class MinQueue {
  private items: { value: number; priority: number }[] = [];
  get size() {
    return this.items.length;
  }
  push(value: number, priority: number) {
    this.items.push({ value, priority });
    this.rise(this.items.length - 1);
  }
  pop(): number | undefined {
    if (!this.items.length) return undefined;
    const first = this.items[0].value;
    const last = this.items.pop()!;
    if (this.items.length) {
      this.items[0] = last;
      this.sink(0);
    }
    return first;
  }
  private rise(index: number) {
    while (index > 0) {
      const parent = Math.floor((index - 1) / 2);
      if (this.items[parent].priority <= this.items[index].priority) break;
      [this.items[parent], this.items[index]] = [this.items[index], this.items[parent]];
      index = parent;
    }
  }
  private sink(index: number) {
    while (true) {
      let child = index * 2 + 1;
      if (child >= this.items.length) break;
      if (child + 1 < this.items.length && this.items[child + 1].priority < this.items[child].priority) child++;
      if (this.items[index].priority <= this.items[child].priority) break;
      [this.items[index], this.items[child]] = [this.items[child], this.items[index]];
      index = child;
    }
  }
}
